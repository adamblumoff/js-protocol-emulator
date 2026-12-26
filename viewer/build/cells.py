"""Work out which block every placed logic cell belongs to.

    python viewer/build/cells.py NETLIST.v FINAL.def

Run once per layout, on the routed netlist and DEF from the layout build. It writes
viewer/data/cells.bin.gz, territory.bin.gz and blocks.json.

Synthesis flattens the design, but registers keep their hierarchical names. Each register
and each net with a hierarchical name pins its driver to a block. The remaining gates take
the block they are most strongly wired to.
"""
import argparse
import gzip
import json
import re
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
import scipy.sparse as sp
from scipy.ndimage import distance_transform_edt, uniform_filter

DATA = Path(__file__).resolve().parents[1] / "data"
SITE, ROW = 480, 3780           # placement grid in nm
BLOCKS = [f"sm{k}{part}" for k in range(4) for part in ("", "-program")] + [
    "sram0", "sram1", "dma-a", "dma-b", "crc32", "mrx", "la", "mem", "spi", "pins", "clock"]
RULES = [(r"u_mem\.(u_la\.|la_|cap_busy)", "la"), (r"u_mem\.(u_dma_a\.|a_)", "dma-a"),
         (r"u_mem\.(u_dma_b\.|b_)", "dma-b"), (r"u_mem\.(u_crc\.|crc_)", "crc32"),
         (r"u_mem\.(u_mrx\.|rx_)", "mrx"), (r"u_mem\.|^s[01]_", "mem"),
         (r"^u_top\.u_spi", "spi"), (r"^u_top\.", "pins")]
KINDS = [("flip-flop", "dfr|sdf"), ("latch", "dlh|dll"), ("delay cell", "dly"), ("clock gate", "lgc"),
         ("multiplexer", "mux"), ("XOR", "xor"), ("XNOR", "xnor"), ("NAND", "nand"),
         ("NOR", "nor"), ("AND-OR-invert", "a[0-9]+oi"), ("OR-AND-invert", "o[0-9]+ai"),
         ("AND-OR", "a[0-9]+o"), ("AND", "and"), ("OR", "or"), ("inverter", "inv"),
         ("buffer", "buf"), ("constant", "tie"), ("logic gate", "")]
OUTPUTS = {"X", "Y", "Q", "Q_N", "L_HI", "L_LO"}


def block_of(net):
    m = re.search(r"g_eng\[(\d)\]\.(mem\b)?", net)
    if m:
        return f"sm{m[1]}-program" if m[2] else f"sm{m[1]}"
    return next((block for pattern, block in RULES if re.search(pattern, net)), None)


def read_netlist(path):
    cells = {}
    for m in re.finditer(r"^\s*(sg13cmos5l_\w+)\s+(\\\S+|\w+)\s*\((.*?)\);", path.read_text(), re.M | re.S):
        if not re.search("decap|_fill|antenna", m[1]):
            pins = re.findall(r"\.(\w+)\s*\(\s*(\\\S+|[\w\[\]]+)\s*\)", m[3])
            cells[m[2].lstrip("\\")] = (m[1], {pin: net.lstrip("\\") for pin, net in pins})
    return cells


def read_def(path):
    text = path.read_text()
    die = [int(v) for v in re.search(r"DIEAREA \( 0 0 \) \( (\d+) (\d+) \)", text).groups()]
    placed = text[text.index("\nCOMPONENTS"):text.index("END COMPONENTS")]
    found = re.finditer(r"^\s*- (\S+) (\S+).*?\( (-?\d+) (-?\d+) \) (\w+)", placed, re.M)
    return die, {m[1].replace("\\", ""): (m[2], int(m[3]), int(m[4])) for m in found}


def assign(cells):
    names = list(cells)
    index = {name: i for i, name in enumerate(names)}
    clock = np.array([bool(re.match("clkbuf|clkload|delaybuf", name)) for name in names])
    fixed = np.where(clock, BLOCKS.index("clock"), -1)
    driver, loads = {}, defaultdict(list)
    for name, (_, pins) in cells.items():
        i = index[name]
        for pin, net in pins.items():
            if pin in OUTPUTS:
                driver[net] = i
                block = block_of(net)
                if block and fixed[i] < 0:
                    fixed[i] = BLOCKS.index(block)
            elif pin != "CLK":
                loads[net].append(i)
    rows, cols, weights = [], [], []
    for net, source in driver.items():
        if clock[source] or not 0 < len(loads[net]) <= 40:
            continue                    # resets and other wide nets say nothing about ownership
        w = len(loads[net]) ** -.5
        for load in loads[net]:
            rows += [source, load]
            cols += [load, source]
            weights += [w, .6 * w]
    graph = sp.csr_matrix((weights, (rows, cols)), shape=(len(names),) * 2)
    degree = np.maximum(np.asarray(graph.sum(1)).ravel(), 1e-9)[:, None]
    known = fixed >= 0
    belief = np.zeros((len(names), len(BLOCKS)))
    belief[known, fixed[known]] = 1
    pinned = belief[known]
    for _ in range(300):
        belief = graph @ belief / degree
        belief[known] = pinned
    owner = belief.argmax(1)
    owner[belief.sum(1) < 1e-6] = BLOCKS.index("pins")
    share = belief.max(1) / np.maximum(belief.sum(1), 1e-9)
    print(f"{len(names)} cells, {known.sum()} named, median agreement {np.median(share):.2f}, "
          f"{(share < .5).mean():.1%} below one half")
    return names, owner


def widths(cells, placed):
    """Cell width in sites, from the gap to the next cell in the same row (fillers included)."""
    rows = defaultdict(list)
    for kind, x, y in placed.values():
        rows[y].append((x, kind))
    gaps = defaultdict(Counter)
    for row in rows.values():
        row.sort()
        for (x, kind), (nx, _) in zip(row, row[1:]):
            gaps[kind][(nx - x) // SITE] += 1
    return {kind: min(found) for kind, found in gaps.items()}


def territory(x, y, w, owner, srams, die):
    """Block index per square micron, for the zoomed-out view."""
    width, height = round(die[0] / 1000), round(die[1] / 1000)
    grid = np.full((height, width), -1)
    top = die[1] - (y + 1) * ROW
    for i in np.flatnonzero(owner != BLOCKS.index("clock")):
        r, c = round(top[i] / 1000), round(x[i] * SITE / 1000)
        grid[max(r, 0):r + 4, c:c + max(1, round(w[i] * SITE / 1000))] = owner[i]
    votes = np.stack([uniform_filter((grid == b).astype(np.float32), 17) for b in range(len(BLOCKS))])
    best = votes.argmax(0)
    empty = votes.max(0) < 1e-4
    near = distance_transform_edt(empty, return_distances=False, return_indices=True)
    best = best[tuple(near)]
    for block, (x0, y0, x1, y1) in srams.items():
        best[height - round(y1 / 1000):height - round(y0 / 1000),
             round(x0 / 1000):round(x1 / 1000)] = BLOCKS.index(block)
    return best.astype(np.uint8)


def anchors(area):
    """The roomiest spot of each block for its name: x and y in microns from the top left, radius."""
    spots = {}
    for i, block in enumerate(BLOCKS):
        inside = np.pad(area == i, 1)
        if inside.any():
            room = distance_transform_edt(inside)[1:-1, 1:-1]
            y, x = np.unravel_index(room.argmax(), room.shape)
            spots[block] = [int(x), int(y), int(room[y, x])]
    return spots


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("netlist", type=Path)
    parser.add_argument("definition", type=Path)
    args = parser.parse_args()
    cells = read_netlist(args.netlist)
    die, placed = read_def(args.definition)
    lef = (DATA.parents[1] / "src/RM_IHPSG13_1P_256x16_c2_bm_bist.lef").read_text()
    size = [round(float(v) * 1000) for v in re.search(r"SIZE ([\d.]+) BY ([\d.]+)", lef).groups()]
    srams = {name: (px, py, px + size[0], py + size[1])
             for name, (_, px, py) in placed.items() if name in ("sram0", "sram1")}
    names, owner = assign(cells)
    width = widths(cells, placed)
    x = np.array([placed[n][1] // SITE for n in names])
    y = np.array([placed[n][2] // ROW for n in names])
    w = np.array([width[cells[n][0]] for n in names])
    short = [cells[n][0].removeprefix("sg13cmos5l_") for n in names]
    kind = np.array([next(i for i, (_, p) in enumerate(KINDS) if re.match(p, s)) for s in short])
    order = np.lexsort((x, y))
    packed = b"".join(a[order].astype(t).tobytes() for a, t in
                      ((x, "<u2"), (y, "u1"), (w, "u1"), (owner, "u1"), (kind, "u1")))
    (DATA / "cells.bin.gz").write_bytes(gzip.compress(packed, 9, mtime=0))
    area = territory(x, y, w, owner, srams, die)
    (DATA / "territory.bin.gz").write_bytes(gzip.compress(area.tobytes(), 9, mtime=0))
    count = Counter(owner.tolist())
    (DATA / "blocks.json").write_text(json.dumps({
        "die": [v / 1000 for v in die], "site": SITE / 1000, "row": ROW / 1000, "count": len(names),
        "area": [area.shape[1], area.shape[0]],
        "blocks": BLOCKS, "cells": [count.get(i, 0) for i in range(len(BLOCKS))],
        "kinds": [k for k, _ in KINDS], "labels": anchors(area),
        "srams": {n: [v / 1000 for v in box] for n, box in srams.items()}}) + "\n")
    print(dict(zip(BLOCKS, (count.get(i, 0) for i in range(len(BLOCKS))))))
    print(Counter(KINDS[k][0] for k in kind))


if __name__ == "__main__":
    main()

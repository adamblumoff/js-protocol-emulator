"""Check the Tang receiver's three register transfers per pin in nextpnr SDF.

This handles the 1 ps nextpnr format and direct or pass-through LUT paths
only. Reject missing paths instead of inferring margins from overall Fmax.
"""
import sys
from pathlib import Path


def read_sdf(path):
    text = Path(path).read_text().replace("\\", "")
    if "(TIMESCALE 1ps)" not in text:
        raise ValueError("expected 1 ps SDF")
    nets, arcs, checks = {}, {}, {}
    instance = None
    for line in text.splitlines():
        line = line.strip()
        if line.startswith("(INSTANCE "):
            instance = line[10:-1]
        elif line.startswith(("(INTERCONNECT ", "(IOPATH ")):
            kind, src, dst, rise, fall = line.rstrip(")").split()
            values = [int(t) for v in (rise, fall) for t in v.strip("()").split(":")]
            if kind == "(INTERCONNECT":
                nets[dst] = (src, min(values), max(values))
            else:
                arcs[instance, src, dst] = (min(values), max(values))
        elif line.startswith("(SETUPHOLD ") and "edge D)" in line:
            _, _, _, edge, clk, setup, hold = line.rstrip(")").split()
            if clk == "CLK)":
                phase, limits = checks.setdefault(instance, (edge[1:], []))
                if phase != edge[1:]:
                    raise ValueError("ambiguous clock phase")
                limits.append((int(setup.rstrip(")").split(":")[-1]), int(hold.split(":")[-1])))
    return nets, arcs, checks


def analyze(path, period=25000):
    nets, arcs, checks = read_sdf(path)

    # Walk backwards through the LUT inserted by the Gowin packer.
    def incoming(cell):
        src, lo, hi = nets[cell + "/D"]
        if src.endswith("/F"):
            lut = src[:-2]
            if not lut.endswith("_passthrough_lut$"):
                raise ValueError("unexpected logic on " + cell)
            [(pin, delay)] = [(pin, arcs[lut, pin, "F"]) for pin in ("I0", "I1", "I2", "I3")
                              if lut + "/" + pin in nets and (lut, pin, "F") in arcs]
            src, a, b = nets[lut + "/" + pin]
            lo += a + delay[0]
            hi += b + delay[1]
        return src, lo, hi

    def clock(cell):
        return nets[cell + "/CLK"]

    def margin(src, dst, phase, target):
        pin, lo, hi = incoming(dst)
        clk, early, late = clock(src)
        other, min_clk, max_clk = clock(dst)
        if (pin != src + "/Q" or clk != other or checks[src][0] != phase or
                checks[dst][0] != target or len(checks[dst][1]) != 2):
            raise ValueError("missing or unexpected path " + src + " -> " + dst)
        setup, hold = map(max, zip(*checks[dst][1]))
        qmin, qmax = arcs[src, "CLK", "Q"]
        # Opposite edges have half a cycle to the next capture edge
        # and half a cycle from the preceding one. Use worst clock skew.
        half = 0 if phase == target else period // 2
        return (period - half + min_clk - late - qmax - hi - setup,
                half + early - max_clk + qmin + lo - hold)

    def receivers(prefix):
        result = {}
        for cell in checks:
            if "." + prefix + "_DFF" not in cell:
                continue
            pad, lo, hi = incoming(cell)
            _, early, late = clock(cell)
            if pad in result:
                raise ValueError("duplicate receiver on " + pad)
            result[pad] = (cell, lo - late, hi - early)
        if len(result) != 8:
            raise ValueError("expected eight independent " + prefix + " inputs")
        return result

    def next_stage(src):
        [dst] = successors[src + "/Q"]
        return dst

    successors = {}
    for dst in checks:
        if dst + "/D" in nets and (".fall_sync_" in dst or ".fall_q_" in dst or ".uio_sync_" in dst):
            successors.setdefault(incoming(dst)[0], []).append(dst)
    rise, fall = receivers("uio_s1"), receivers("fall_s1")
    for i in range(8):
        pad = "uio_IOBUF_IO" + ("_" + str(i) if i else "") + "/O"
        r, rmin, rmax = rise[pad]
        f, fmin, fmax = fall[pad]
        if clock(r)[0] != clock(f)[0]:
            raise ValueError("different receiver clocks on " + pad)
        sync = next_stage(f)
        yield (i, max(abs(rmin - fmax), abs(fmin - rmax)),
               *margin(r, next_stage(r), "posedge", "posedge"),
               *margin(f, sync, "negedge", "negedge"),
               *margin(sync, next_stage(sync), "negedge", "posedge"))


if __name__ == "__main__":
    rows = list(analyze(sys.argv[1]))
    print("ps   skew_bound   rise_setup hold   fall_setup hold   half_setup hold")
    for row in rows:
        print("%2d %10d %13d %5d %12d %5d %12d %5d" % row)
    if any(min(row[2:]) <= 0 or row[1] >= 12500 for row in rows):
        sys.exit("Nonpositive margin or phase ordering at risk")

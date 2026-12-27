"""Render the submitted layout into the image tiles that viewer/viewer.js loads.

    python viewer/build/tiles.py OUT_DIR [--jobs N]

Writes OUT_DIR/tiles/<view>/<level>/<column>_<row>.avif, an overview and a small preview per
view, and tiles.json. Each level doubles the resolution of the one before. The overview is
level 0.
"""
import argparse
import io
import json
import multiprocessing as mp
import os
from pathlib import Path

import klayout.db as db
import klayout.lay as lay
import numpy as np
from PIL import Image
from scipy.ndimage import gaussian_filter

LAYOUT = Path(__file__).resolve().parents[1] / "data" / "protocore.oas"
SCALE = 12          # pixels per micron at the deepest level
TILE = 512
LEVELS = 5          # 0.75 to 12 pixels per micron
BLOCK = TILE * 4    # rendered at once, plus a margin so shadows cross block edges
MARGIN = 16
QUALITY = 55
PREVIEW = 512       # width of the image that goes inside the page

# name: GDS layer, color, opacity, shadow cast on what lies below, edge highlight
SILICON = [("nwell", 31, "#22363f", 1, 0, 0),
           ("active", 1, "#3f8f86", .95, .3, 0),
           ("pactive", 14, "#c98a4b", .9, 0, 0),       # p-type: active under the pSD mask
           ("poly", 5, "#c4473a", .95, .35, .25),
           ("contact", 6, "#f3ead8", 1, 0, 0)]
METAL1 = [("metal1", 8, "#6f8fb3", .92, .5, .35)]
WIRING = [("via1", 19, "#e8eef5", 1, 0, 0),
          ("metal2", 10, "#c9a24a", .95, .5, .35),
          ("via2", 29, "#fff4d0", 1, 0, 0),
          ("metal3", 30, "#5e9c8f", .95, .5, .35),
          ("via3", 49, "#e8fff8", 1, 0, 0),
          ("metal4", 50, "#d9d4c8", .95, .55, .35)]
VIEWS = [("transistors", SILICON), ("cells", METAL1), ("wiring", WIRING)]
SUBSTRATE = "#1b2a33"

view = nodes = die = out = None


def rgb(code):
    return np.array([int(code[i:i + 2], 16) for i in (1, 3, 5)], np.float32) / 255


def start(out_dir):
    global view, nodes, die, out
    out = Path(out_dir)
    v = lay.LayoutView(options=lay.LayoutView.LV_Naked)
    v.load_layout(str(LAYOUT), False)
    v.max_hier()
    for key, value in (("background-color", "#000000"), ("grid-visible", "false"),
                       ("text-visible", "false"), ("cell-box-visible", "false")):
        v.set_config(key, value)
    v.clear_layers()
    names = {}
    for _, stack in VIEWS:
        for name, layer, *_ in stack:
            p = lay.LayerPropertiesNode()
            p.source = f"{layer}/0@1"
            p.fill_color = p.frame_color = 0xFFFFFF
            p.dither_pattern = 0
            p.width = 0
            p.visible = False
            v.insert_layer(v.end_layers(), p)
            names[name] = len(names)
    each = list(v.each_layer())
    view, nodes = v, {name: each[i] for name, i in names.items()}
    die = v.active_cellview().cell.dbbox()


def coverage(name, x, y, w, h):
    """Anti-aliased coverage of one layer. x and y are pixels from the top left of the die."""
    for other, node in nodes.items():
        node.visible = other == name
    box = db.DBox(x / SCALE, die.top - (y + h) / SCALE, (x + w) / SCALE, die.top - y / SCALE)
    png = view.get_pixels_with_options(w, h, 1, 3, 0, box).to_png_data()
    return np.asarray(Image.open(io.BytesIO(png)).convert("L"), np.float32) / 255


def lay_over(image, a, color, opacity, shadow, edge):
    if shadow:
        cast = gaussian_filter(np.roll(a, (2, 2), (0, 1)), 1.3) * (1 - a)
        image = image * (1 - shadow * cast)[..., None]
    paint = rgb(color)[None, None]
    if edge:
        lit = a - np.roll(a, (1, 1), (0, 1))
        paint = np.clip(paint * (1 + edge * lit[..., None]), 0, 1)
    k = (a * opacity)[..., None]
    return image * (1 - k) + paint * k


def save_tiles(pixels, name, level, x0, y0, edge=None):
    folder = out / "tiles" / name / str(level)
    folder.mkdir(parents=True, exist_ok=True)
    for y in range(0, pixels.shape[0], TILE):
        for x in range(0, pixels.shape[1], TILE):
            Image.fromarray(pixels[y:y + TILE, x:x + TILE]).save(
                folder / f"{(x0 + x) // TILE}_{(y0 + y) // TILE}.avif", quality=QUALITY, speed=8, max_threads=1)


def halve(p):
    p = np.pad(p, ((0, p.shape[0] % 2), (0, p.shape[1] % 2), (0, 0)), mode="edge").astype(np.uint16)
    return ((p[::2, ::2] + p[1::2, ::2] + p[::2, 1::2] + p[1::2, 1::2] + 2) // 4).astype(np.uint8)


def render_block(job):
    x, y, w, h = job
    box = (x - MARGIN, y - MARGIN, w + 2 * MARGIN, h + 2 * MARGIN)
    image = np.ones((box[3], box[2], 3), np.float32) * rgb(SUBSTRATE)
    active = None
    small = {}
    for name, stack in VIEWS:
        for layer, _, *paint in stack:
            a = coverage(layer, *box)
            if layer == "active":
                active = a
            elif layer == "pactive":
                a = a * active
            image = lay_over(image, a, *paint)
        done = image[MARGIN:-MARGIN, MARGIN:-MARGIN]
        done = (np.clip(done, 0, 1) * 255 + .5).astype(np.uint8)
        save_tiles(done, name, LEVELS - 1, x, y)
        small[name] = halve(done)
    return x, y, small


def pyramid(job):
    name, pixels = job
    for level in range(LEVELS - 2, 0, -1):
        save_tiles(pixels, name, level, 0, 0)
        pixels = halve(pixels)
    whole = Image.fromarray(pixels)
    whole.save(out / "tiles" / f"{name}.avif", quality=QUALITY, speed=6)
    whole.resize((PREVIEW, round(PREVIEW * whole.height / whole.width)), Image.LANCZOS).save(
        out / "tiles" / f"{name}-small.webp", quality=50, method=6)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("out")
    parser.add_argument("--jobs", type=int, default=os.cpu_count())
    args = parser.parse_args()
    layout = db.Layout()
    layout.read(str(LAYOUT))
    box = layout.top_cell().dbbox()
    width, height = round(box.width() * SCALE), round(box.height() * SCALE)
    jobs = [(x, y, min(BLOCK, width - x), min(BLOCK, height - y))
            for y in range(0, height, BLOCK) for x in range(0, width, BLOCK)]
    half = {name: np.zeros(((height + 1) // 2, (width + 1) // 2, 3), np.uint8) for name, _ in VIEWS}
    context = mp.get_context("spawn")
    with context.Pool(args.jobs, start, (args.out,)) as pool:
        for x, y, small in pool.imap_unordered(render_block, jobs):
            for name, pixels in small.items():
                half[name][y // 2:y // 2 + pixels.shape[0], x // 2:x // 2 + pixels.shape[1]] = pixels
        pool.map(pyramid, list(half.items()), chunksize=1)
    (Path(args.out) / "tiles.json").write_text(json.dumps(
        {"width": width, "height": height, "tile": TILE, "levels": LEVELS, "scale": SCALE}))


if __name__ == "__main__":
    main()

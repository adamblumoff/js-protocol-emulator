"""Put the page together from viewer/ and the tiles that build/tiles.py rendered.

    python viewer/build/page.py TILES_DIR OUT_DIR

Everything the first frame needs goes inside index.html, so it takes one request. The other
files carry a hash of their contents in their names, so a page never mixes two versions.
"""
import argparse
import base64
import hashlib
import json
from pathlib import Path
import shutil

VIEWER = Path(__file__).resolve().parents[1]
DATA = VIEWER / "data"


def digest(*paths):
    return hashlib.sha256(b"".join(p.read_bytes() for p in paths)).hexdigest()[:10]


def uri(path, kind):
    return f"data:{kind};base64,{base64.b64encode(path.read_bytes()).decode()}"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("tiles", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    args.out.mkdir()

    def hashed(path):
        name = f"{path.name.split('.')[0]}-{digest(path)}{''.join(path.suffixes)}"
        shutil.copy(path, args.out / name)
        return name

    # the same layout and renderer keep the same address, so returning visitors keep their tiles
    tiles = f"tiles-{digest(DATA / 'protocore.oas', VIEWER / 'build' / 'tiles.py')}"
    shutil.copytree(args.tiles / "tiles", args.out / tiles, ignore=shutil.ignore_patterns("*-small.webp"))
    shutil.copy(DATA / "protocore.oas", args.out / "tinytapeout.oas")

    small = {p.name.removesuffix("-small.webp"): uri(p, "image/webp") for p in args.tiles.glob("tiles/*-small.webp")}
    font = hashed(VIEWER / "instrument-sans.woff2")
    data = {"info": json.loads((DATA / "blocks.json").read_text()), "tiles": json.loads((args.tiles / "tiles.json").read_text()),
            "tilePath": tiles, "cells": hashed(DATA / "cells.bin.gz"),
            "territory": uri(DATA / "territory.bin.gz", "application/gzip"),
            "previews": {name: image for name, image in small.items() if name != "wiring"}}
    page = (VIEWER / "index.html").read_text()
    for mark, text in {
        "@css@": (VIEWER / "viewer.css").read_text().replace("instrument-sans.woff2", font),
        "@font@": font,
        "@wiring@": small["wiring"],
        "@data@": json.dumps(data, separators=(",", ":")),
        "@js@": (VIEWER / "viewer.js").read_text(),
    }.items():
        if page.count(mark) != 1:
            raise SystemExit(f"index.html: expected one {mark}")
        page = page.replace(mark, text)
    (args.out / "index.html").write_text(page)


if __name__ == "__main__":
    main()

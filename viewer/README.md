# Die viewer

The page at [adamblumoff.github.io/js-protocol-emulator](https://adamblumoff.github.io/js-protocol-emulator/) shows the submitted layout from the whole die down to single transistors. Pick a protocol to see which blocks its program uses.

The page draws image tiles on a 2D canvas, so it needs no GPU and never parses the layout. One 41 KB file holds the script, a small image of each layer and the block map, so the chip appears and responds after a single request. Sharp tiles follow for the area in view. Once those are in, the browser fetches the tiles that a small move or a zoom would need, except on slow or metered connections. At most 72 stay decoded.

Tiles, cells and font carry a hash of their contents in their names, so a cached page never mixes two builds. If a file is gone, the page fetches itself again.

| File | Role |
|---|---|
| `viewer.js` | Draws the tiles and blocks, and lists the blocks each protocol uses |
| `build/tiles.py` | Renders `data/protocore.oas` into tiles. The [pages workflow](../.github/workflows/pages.yaml) runs it |
| `build/page.py` | Puts the page together. The same workflow runs it |
| `build/cells.py` | Assigns each of the 52,821 logic cells to a block. Run it by hand after a new layout |
| `data/protocore.oas` | The layout from [run 51812483079](https://github.com/adamblumoff/js-protocol-emulator/actions/runs/51812483079) |

Synthesis flattens the design, so block membership is partly inferred. The 6,190 cells that drive a named signal or belong to the clock tree are certain. Each other cell takes the block it is wired to most strongly.

To view it locally, which takes about four minutes the first time:

```sh
pip install -r viewer/build/requirements.txt
python viewer/build/tiles.py site
python viewer/build/page.py site public
python -m http.server -d public
```

After a new layout build, copy its `.oas` file over `data/protocore.oas` and run `python viewer/build/cells.py NETLIST.v FINAL.def` on the routed netlist and DEF.

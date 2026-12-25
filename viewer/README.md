# Die viewer

The page at [adamblumoff.github.io/js-protocol-emulator](https://adamblumoff.github.io/js-protocol-emulator/) shows the submitted layout from the whole die down to single transistors. Pick a protocol to see which blocks its program uses.

The page draws image tiles on a 2D canvas, so it needs no GPU and never parses the layout. The browser fetches only the tiles in view and keeps at most 72.

| File | Role |
|---|---|
| `viewer.js` | Draws the tiles and blocks, and lists the blocks each protocol uses |
| `build/tiles.py` | Renders `data/protocore.oas` into tiles. The [pages workflow](../.github/workflows/pages.yaml) runs it |
| `build/cells.py` | Assigns each of the 52,796 logic cells to a block. Run it by hand after a new layout |
| `data/protocore.oas` | The layout from [run 51250406828](https://github.com/adamblumoff/js-protocol-emulator/actions/runs/51250406828) |

Synthesis flattens the design, so block membership is partly inferred. The 6,190 cells that drive a named signal or belong to the clock tree are certain. Each other cell takes the block it is wired to most strongly.

To view it locally, which takes about four minutes the first time:

```sh
pip install -r viewer/build/requirements.txt
python viewer/build/tiles.py site
cp -r viewer/*.* viewer/data site/ && cp viewer/data/protocore.oas site/tinytapeout.oas
python -m http.server -d site
```

After a new layout build, copy its `.oas` file over `data/protocore.oas` and run `python viewer/build/cells.py NETLIST.v FINAL.def` on the routed netlist and DEF.

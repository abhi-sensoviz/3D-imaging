# Source of the printed guide

`guide.html` is the guide. `build.py` turns it into `../3D-Scanner-Guide.pdf`.

## Build the PDF

```
cd scan3d/Docs/guide-src
python3 build.py
```

It needs `google-chrome` (it prints the page, without a window and without network) and `pdftotext` (from poppler-utils). It runs Chrome two or more times: the first pass finds the page of every heading, and the next pass writes those page numbers into the contents.

## Folders

| Folder | What is in it |
|---|---|
| `img/` | Photos and pictures (real camera pictures, the back of the light, the board, typical faults). |
| `shots/` | Screenshots of the program, taken in the demo (`./start.sh --demo`). |
| `fig/` | Drawings (SVG): the rig, the camera views, the 13 board positions, how to place a part for combining. |
| `cards/` | Small pictures of the stripe pictures in the light. |

`make_figs.py` draws `fig/` and `cards/` again from the program's own numbers. Run it with the program's Python: `~/scan3d-env/bin/python make_figs.py`. `make_combine_fig.py` draws `fig/combine.svg`.

Change the text in `guide.html`, then build again. The headings `<h1 id="…">` and `<h2 id="…">` make the contents.

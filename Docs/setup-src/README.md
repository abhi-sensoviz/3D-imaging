# Source of the setup document

`setup.html` is the document "1 camera, 2 or 4 lights: setup and maths". `build.py` turns it into
`../3D-Scanner-1-Camera-2-or-4-Lights.pdf`.

## Build the PDF

```
cd scan3d/Docs/setup-src
~/scan3d-env/bin/python make_figs.py        # numbers.json and fig/*.svg
~/scan3d-env/bin/python shadow_study.py     # shadows.json, takes a few minutes
python3 build.py                            # the PDF
```

The first two steps are needed only after a change of the design numbers or the drawings. `build.py` needs
`google-chrome` (it prints the page, without a window and without network) and `pdftotext` (from poppler-utils). It runs
Chrome two or more times: the first pass finds the page of every heading, the next writes those page numbers into the
contents.

## How the numbers get into the text

Every number of the design is computed in `make_figs.py`, from a few values at its top: the height of the lenses `H`,
the tilt of the lights `TILT`, the camera lens `LENS` and its f-number, and the option with the camera higher up
(`HIGH`, `HIGH_LENS`). The light's own lens comes from the rig's calibration in `../../calibration-data`. In
`setup.html`, `{{name}}` stands for the value `name` of `numbers.json` or `shadows.json`. A name that is in neither
stops the build. So: change a value at the top of `make_figs.py`, run the three steps, and every number, table and
drawing follows.

## Folders and files

| File | What it is |
|---|---|
| `setup.html` | the text |
| `make_figs.py` | all numbers (`numbers.json`) and the drawings (`fig/`) |
| `shadow_study.py` | how much of a crowded board each layout measures (`shadows.json`); needs open3d |
| `fig/` | drawings (SVG) |
| `shots/` | screenshots of the program, taken in the demo (`./start.sh --demo`) |
| `build.py`, `print.sh` | make the PDF |

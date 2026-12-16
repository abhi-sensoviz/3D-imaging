# Notes

Findings about the scanner, newest first.

## 2026-12-16: Combining scans

**Question:** can several scans (top, tilted, sides) be combined to get all sides of an object?

**Answer:** yes, this is now built in. Choose 2 or more scans in *Earlier scans* (Ctrl or Shift) and press **Combine**. Guide: section 5.6.

### How it works (`combine.py`)

1. **Cut out the object.** Drop the table (points less than 1 mm above it), loose points and small pieces.
2. **Rough fit.** Shape features (FPFH) with RANSAC and Fast Global Registration, from 8 random starts. The best two results are also tried flipped by 180° about the object's 3 main axes, because symmetric objects often fit upside down.
3. **Fine fit.** Point-to-plane ICP from coarse to fine, with a robust (Tukey) loss.
4. **Choose.** Among the results whose overlap is at least 10 %, keep the one with the best overlap / gap². The gap is the RMS distance between the scans where they overlap (points within 0.5 mm).
5. **Order.**
   - Each scan is fitted onto the model built so far, starting with the oldest.
   - Scans that failed get a second try at the end.
   - Then every scan is fitted once more onto all the others.
   - A scan with gap above 0.15 mm or overlap below 10 % is left out, and the program says so.
6. **Surface.**
   - Poisson reconstruction of all points.
   - Trimmed where it is farther than about 0.4 mm from any measured point.
   - The colours come from the white pictures.

The result is a normal scan folder named `… combined`, in the place of the first scan, with `combined.txt` (overlap and gap of each scan).

### Tests

- **Synthetic tests:** two independent, partly overlapping samplings of simulated parts (pliers, caliper, ring, disc). Error below 0.1° and 0.03 mm, gap about 0.05 mm, under 2 s each.
- **Demo:** 3 scans of the demo part, turned 45° in between. They fit within 0.039 mm, and the result is 150.7 × 92.8 × 24.0 mm (one scan: 149–150 × 92 × 24.0 mm).
- **Real scans:** not yet tried.

### Limits

- **Symmetric objects** (a nut, a disc) can still be fitted the wrong way round, about 1 time in 5 for the nut. Fix: a small lump of clay on the object as a mark.
- **Overlap:** each scan needs about 1/3 overlap with the others. Tilt or turn by at most about 45° between scans.
- **Supports:** clay and blocks that touch the object stay in the result.

## 2026-12-16: Sparse scans and missing sides

**Question:** the scans are a little sparse, and the sides of objects are not captured. Would more fringe patterns help, or does the rig have to change?

**Answer:** neither. The camera pictures are too dark. Raise the light and the exposure. The sides are a separate problem: the light shines straight down onto them.

### What was measured

These numbers come from the saved pictures of every scan in `~/3D-Scans/scans`: white (`00.png`), black (`01.png`) and the 16 stripe pictures. Both cameras were checked.

- In the 4 scans of 15 Dec, 18:11–18:16 (two circuit boards, a nut), only **38–44 %** of the lit pixels gave points.
- Almost none of the pixels were lost because they were too bright (0–1 %). The rest were too weak:
  - the stripes were too faint to read: fringe contrast below 6, the `min_contrast` in `scan3d.scan`
  - or the white picture was hardly brighter than the black one: white − black below 12.
- In the pixels that did give points, the white picture was only about **25 of 255**. For comparison, the disc scan of 14:10 had 56–73 there and 61 % of its pixels gave points.
- On the table at the edge of the lit area, white − black is only about **11 of 255**, in all 21 scans since 13:16. The brightest 1 % of each picture reaches only 30–160.
- `~/3D-Scans/settings.ini` has `light/brightness=1` (of 249) and `cameras/exposure=1` (1 frame = 8.3 ms, the shortest).
  - The file was saved at 18:16:54, 10 s after the last scan.
  - The light level is the same in all scans, so the same settings were probably used all along. This is inferred, not checked.

### Why more patterns would not help

- A scan now uses 16 stripe pictures: 1, 8 and 64 fringes across the picture, with 4, 4 and 8 steps (`SCAN_COLUMNS` in `patterns.py`).
- Twice as many pictures lower the noise only by about 1.4 times (√2), and the scan takes twice as long.
- Four times more light gives four times more signal. That brings the weak pixels above the limit.

### What to do

1. On the Light page, raise the brightness to about 150–200.
2. Put the object in place and press **Find the best exposure** on the Scan page. It picks the longest exposure at which the white picture is not too bright.
3. Scan again and compare the number of points.

This has not been tried yet. A new scan with more light will show how much it helps.

If shiny metal then gets too bright, the exposure stays short for the whole picture. A fix would be to take each scan at two exposures and keep the better reading for every pixel (not built yet).

### Why the sides are missing

- The light is straight above the table, so vertical sides get almost no stripes.
- The cameras are 25° from the light, so they see vertical sides only at a steep angle.
- Neither more patterns nor moving the cameras fixes this.
- To capture the sides, tilt the object (for example on a 30–45° wedge) or turn it, and scan again.
- Then combine the scans into one surface: see the entry "Combining scans" above.

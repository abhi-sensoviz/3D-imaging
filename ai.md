# Notes

Findings about the scanner, newest first.

## 2026-12-17: Step 6 "lost" in the combined scan; board step 2 refused; 4 lights and 1 camera

**1. "guided 6 had this much data but combination lost it"** (comb, Top and sides, 16:10–16:21, step 6 taken 9 times).
- The fit is right (turn 358°, raised side opposite to step 5). Step 6 was raised only 19°.
- 95 % of step 6's points above the table are in the combined surface (within 0.3 mm). Only 12 % of them are surface no other step had; steps 1–5 had seen the rest. So it adds 7 %.
- What is missing is the bottom of the low (−x) end, the arches near the table: within 1 mm of the table everything is cut, and just above it the end face is lit at a grazing angle and measured thinly, so `piece()`'s speck filter (0.5 mm cells, at least 0.4 × the usual count, then open 3 × 3) drops about a third of that face. Raising the side more (30°) lifts the end higher and lights it better.
- Tried and dropped: keeping corners of no triangle that lie densely (dense, on their neighbours' surface: as exact as mesh corners, 0.007–0.014 mm). On the raised ends of steps 5 and 6 most of these are lone pixels whose neighbours failed (probably out of focus 20–25 mm above the table). Kept loosely, they let the board 18:03:47 pass as bracket step 3 (wrong part accepted); kept only on steep faces they add under 2 %. Step 6 stayed at 6–7 % new either way. A 3D speck filter instead of the top-view cells would be the better way, if needed.

**2. Board step 2 refused ("23 % of it lies in space that the scans before saw empty")** (Nucleo board on perfboard, 16:25–16:26).
- The board is larger than the lit area (120 × 70 mm). In step 1 a strip of table shows at the right, so the table is found and the board top (7.7 mm) is kept: 196,753 points. Turned a quarter, the board covers the whole lit area: the board top is taken as the table and cut, leaving only component tops (7,609 points, 28 × 43 mm, 1–4 mm high). Nothing fits (best gap 0.16 mm, empty 22 % or more): the refusal is right.
- Possible program fix (not made): all steps of a guided scan lie on the same table, and the light's height above the found table (`light_height`, about 195 mm on the real table) shows when the "table" is a raised board top (about 7.7 mm less): such a step could keep the board top. Until then: a strip of table must show in every step, or use only step 1 for boards larger than the lit area.

**3. "4 DLP, 1 camera: what will I get?"** Simulated (ray casting, a point counts if a camera sees it and a light shines on it from the same side, neither over 80° from the surface), not measured:
- The comb (its 6-step combined scan as the shape): your rig (light above, cameras ±24°) and 4 lights at 30° + 1 camera above both get 42 % of the surface in one scan: tops 95 %, steep sides 5 %. With one camera above, vertical walls are edge-on; with one light above they are not lit. Either way the result is a height map seen from above.
- A made-up board (two 8.5 mm headers 3 mm apart, a 10 mm capacitor, USB socket, chip): the floor of the 3 mm gap is 0 % on your rig, 94 % with 4 lights + 1 camera; elsewhere both see the board top (79 % / 82 %). Four lights help in narrow gaps beside tall parts and on shiny parts (another light may not glare), not on side walls.
- Pictures: scratchpad `fourlight/four_lights.png` and `four_lights_pcb.png` (lost when the scratchpad is cleared).

## 2026-12-17: Guided scans: one side face of a comb part missing

**Report:** "other side is not coming in scan?" (comb part with four curved ribs, 39 × 19 × 14.6 mm, Top and sides, 14:55–15:06, steps 3 and 4 retaken).

- Both side faces were measured: step 3 (15:06:04, near side raised) shows the far face, step 4 (15:06:39, far side raised) the near face. The two faces look the same (a plate with three slots).
- **Cause:** step 4 was fitted turned 179°, so its face lay on step 3's face (14 % new instead of 47 %). The right fit (turn 358.6°, tilt 35.6°, gap 0.093 mm) was found and passed every test, but had 7 % in empty space against 2 % for the half-turned one, so `best_fit` left it out before the planned-turn rule (only fits within 3 points of the least empty space are compared).
- The 7 % came from step 2 (flat, turned): in the right pose the near face of step 4 lies 0.3–0.8 mm outside the outline that step 2 saw from above (y 3.2–3.7 mm, the outline at 4.0 mm), where step 2 saw the table. `Seen` allowed only one pixel (0.25 mm) beside the edges of what a scan measured (along the ray it allows 1 mm, `IN_FRONT`).
- **Fix:** `BESIDE = 0.5` mm in combine.py: `Seen` takes the nearest point within 0.5 mm (erode 5 × 5 instead of 3 × 3). The right fit then has 0 % in empty space and the planned turn wins: step 4 adds 47 %, the raised side is opposite to step 3's, both faces are in the combined scan. With 0.75 or 1 mm it is the same; 0.5 mm is the smallest that does it.
- **Tests:** all real guided sessions of 16–17 Dec give the same fits as before (bar a and b, grid c, bracket d, session 12:48–12:53); the comb's earlier tries (14:59:04, 15:01:13) also fit right (35 % and 54 % new); the board 18:03:47 as a wrong step 3 is still refused (43 %, was 46 %); normal Combine of the board pair 0.041 mm, 98 %, and of the bracket scans 13:53–13:55 62.3 mm long, 0 % in empty space (both as before).

## 2026-12-17: Guided scans: retake one step

**Request:** "add option to retake one step in guided scan".

- On the guide card every done step has a **Retake** link, every skipped step a **Scan now** link (`rig.retake_step(k)`: it only sets `guide.at = k`). The row being retaken reads "Step 2, again. …" and says which scan is used until then; the Scan button says "Scan step 2 of 6 again"; **Skip this step** becomes **Keep the scan before** (`skip_step` leaves a done step as it is).
- The old scan of the step stays in use until a new one fits: `fit_step` fits the new scan onto all other scans except the step's old one (`done[k].piece`), and `take_step` swaps it in only when it fitted. A refused retake changes nothing; its message adds "The scan of this step from before is still used: press Keep the scan before to go on with it."
- After any step the card goes on with the first step that is neither done nor skipped (`next_step`), so a retake in the middle returns to where you were.
- Retaking step 1: the other scans keep their places (the frame of the old step 1); `fit()` now keeps a pose that `pieces[0]` already has instead of setting it to identity. combined.txt then names no scan "the first". If step 1 was the only scan, it simply starts again (new `base` and `standing`).
- Retaking a skipped step ("Scan now") is a normal new scan (`retaking()` is only true for a done step).
- The retaken scan moves to the end of `guide.pieces`, so combined.txt lists it last.

**Tests:** grid session 11:57–12:00 (in ~/3D-Scans/old): retake step 5 and step 1 with the same scans (fit again, 0.049–0.098 mm, empty 0–2 %), the board 18:03:47 as a retake of step 3 (refused, old scan kept, Keep the scan before goes on). Session 12:48–12:53: skip step 3, retake step 2 while steps 5 and 6 are open (back to step 5 after it), Scan now on step 3 (47 % new); the fit numbers equal the 12:51 combined scan. Retake while busy is refused. Demo in the window: see the guide, section 5.7.

## 2026-12-17: Guided scans on the real rig: two wrong fits

**Reports:** "not properly aligning?" (the bar with holes, 11:44–11:50, step 2 turned by a quarter) and "step 4, 5, 6 not attaching anything" (a grid-like part, 11:57–12:00, Top and sides).

**1. Flat turns slid sideways.** Step 2 of the bar fitted with a gap of 0.07 mm, but turned by about 4° and shifted by 2–3 mm: the holes of the two scans were apart (measured by laying the outlines over each other). Point-to-plane ICP cannot see a flat face slide along itself; from above, a turned part shows almost only flat faces (the walls are not seen), so nothing pulled it into place. A second reason in the 11:49:44 scan: the low end of the bar was measured thinly there (1–15 points per 0.5 mm cell instead of about 20), so `piece()`'s speckle filter dropped it, and the two scans did not show the same shape.
- **Fix: `lay_flat()`** (combine.py). For a scan tilted less than 10° against the first, after the 3D fit the edges of the two top views (outline, rims of holes, steps of more than 1 mm; only surfaces facing up) are laid onto each other with a 2D ICP (`lay_on_edges`: turn about the vertical + shift, from 3 mm down to 0.4 mm reach, worst fifth of the pairs left out). Kept only if overlap, gap and empty space are at least as good, the turn is under 10° and the shift under 5 mm, and only for a fit that already passed. Also done after the final "all scans onto each other" round.
- Result: the holes of the turned scans now lie 0.2–0.5 mm apart (was 1.4–3 mm), turn measured 89.8–90.1° (was 82–86°).
- Tried and dropped: an ECC image fit of the top views (made one pair 4 mm worse), and letting the speckle filter close small gaps first (`solid_cells` with closing: it kept more of the thin low end, but also noise along raised edges, and the tilted bracket fit got worse: 10 % in empty space instead of 1 %).
- The hole distances agree between all of today's scans (45.1 / 44.3 / 8.8 mm, within 0.1 mm), so the calibration of 16 Dec 17:52 is consistent across the field; only the fit was wrong.

**2. A part that looks the same after a half turn fitted half turned.** Step 4 (far side raised) of the grid part fitted turned by 178°: its wall then lay on the wall that step 3 had shown, so it added 1 % and one long wall stayed missing. The right fit (turn 358°, far side up) was found too, with 42 % new surface, gap 0.088 mm, 0 % in empty space, but the score (overlap / gap²) prefers fits that lie on what was seen before.
- **Fix:** `plan()` now gives the turn about the vertical to prefer: the planned turn for flat steps, and no turn against step 1 for raised steps ("turn it back as in step 1"); none for upside down. In `best_fit`, of the fits that pass every test (empty space at most the least + 3 %, gap at most twice the best's + 0.02 mm) the one nearest to that turn wins (`motion()` turn), then the best score. Step 4 now adds 44 % and both long walls are there.
- Steps 5 and 6 (left / right side raised) were raised only 16–17°, so they show little of the short ends (3–9 % new). The "hardly raised" hint now comes below 20° (was 15°).

**Tests (final code):** the four real sessions through `fit_step`/`take_step` (bar twice, grid, bracket 13:53/13:55): all steps fit, empty space 0–2 %; the board 18:03:47 as a wrong step 3 is still refused (46 %); normal Combine of the board scans 18:03:47 + 18:04:50: 0.041 mm, 98 % (was 0.039 mm, 99 %); the bracket's tilted steps are the same as before (the edge step does not act on tilted scans).

**Guide:** the source is now in `Docs/guide-src` (rebuilt from the conversation log: the same PDF to the pixel), with a new section 5.7 Guided scans. `python3 build.py` there writes `Docs/3D-Scanner-Guide.pdf`.

## 2026-12-17: Guided scans

**Request:** a multi-scan option in which the program says how to place the part for each scan, for better combined scans.

### How it works

- Scan page → **Guided scans** → choose a plan:
  - **Top only** (4 scans): flat, then three quarter turns to the left. For circuit boards and flat parts: fills the shadows behind tall parts.
  - **Top and sides** (6 scans): flat, a quarter turn, then back as in step 1 with each side raised by about 30° in turn (near, far, left, right).
  - **All around** (8 scans): Top and sides, then upside down, and upside down turned a quarter.
- Each step shows a small drawing (seen from above, far side up) and its instruction. The Scan button says "Scan step 2 of 6". Steps can be skipped.
- After every scan, the scan is fitted onto the scans of the steps before and one combined scan "… guided combined" is saved again (the same folder each time). The single scans stay too ("… guided 1", "… guided 2").
- The step list shows what was measured: "turned 90° to the left, 5% new surface", "tilted 28°, 12% new surface". If a turn step was hardly turned (under 20°) or a tilt step hardly raised (under 20°; was 15° until the 17 Dec fix below), the program says so (the board scan 18:04:50, raised 3.4°, gets "It was hardly raised"). A quarter turn of a flat part rightly adds only a few % of new surface.
- A scan that does not fit is not taken: the program says why and asks to scan that step again.

### In combine.py

- `plan(kind, degrees, base)`: first guesses from the plan (all four quarter turns; for a raised side eight directions; upside down with four turns), started from farther away (4 × the rough voxel). People turn by eye and do not know the directions of the table frame, so all directions are tried.
- Of fits nearly as good as the best (score at least 90 %, same empty space), the one nearest the planned turn wins. (Changed the same day: see "two wrong fits" above; now any fit that passes every test can win if it is nearest to the planned turn, and raised steps prefer no turn.)
- `fit()` keeps the poses of scans fitted before (one scan more per step); `surface()` builds the surface after. `why_not()` says in words why a scan did not fit.
- `motion(pose)`: how far the part was turned (left, seen from above) and tilted.
- The table frame is right-handed with Z up (`scan3d.upright`), so "to the left, seen from above" is a positive turn about Z.

### Tests

- Real scans without the window: the bracket 13:53:07 (step 1), then the board 18:03:47 as step 3 (refused: "46% of it lies in space that the scans before saw empty. It may be another part"), then the bracket tilted 13:55:23 and 13:55:43 (fit: tilted 26° and 29°, 17% and 25% new, 62.3 mm long; the real part is 61.5 mm). 4–8 s per step.
- Without a plan the fits are the same as before (bracket and board scans).
- Demo, in the window: Top and sides with steps 2, 5 and 6 skipped (tilts measured 30°, the demo raises exactly 30°; gaps 0.042 and 0.037 mm), Start again, Top only, Close. The demo can now raise one side of its part (`simulate.raised_part`, with the table as a plane of its own).
- The demo part is drawn like a picture (y towards you), so in its own frame a turn to the left is minus degrees; the first test showed the demo turning right, which the fit measured correctly as 270°.

## 2026-12-16: Combine of two board scans failed ("The scans do not fit together")

**Question:** the Arduino scans 18:03:47 (flat) and 18:04:50 (tilted a little) did not combine.

- **Cause: Combine's table cut threw away the board in 18:03:47.** The board lay flat, its top 1.6–3.2 mm above the table. `table_surface` took every 5 mm square within 3 mm of the table as possible table, so it laid its curved table through the board top (up to 3.35 mm high) and cut 3 mm above it. Only 9 % of the points were left: the tall parts, 32 × 38 mm, all above 7.6 mm.
- In 18:04:50 the board lay higher (4.5 mm), so it was kept (89 × 50 mm). One scan was the board, the other a few parts on it: overlap 5.6 %, 10 % is needed.
- **Fix in `combine.table_surface`:** the table squares start with those within 0.5 mm of height 0 (where the scan put the table) and grow square by square to neighbours that lie on the curved surface. A table corner that rises slowly is still reached; the edge of a board is a step, so its top is not.

| Scan | Before | After |
|---|---|---|
| 18:03:47 board | table up to 3.35 mm under it, 14,588 points, 32 × 38 mm | table up to 0.3 mm, 201,288 points, 93 × 53 mm |
| 18:04:50 board | 190,463 points | 190,089 points |
| bracket 12:08:34, 12:09:52, 12:10:19, 13:53:07, 13:55:23, 13:55:43 | | the same as before (the table corner up to 1.4–1.7 mm still cut) |

- The two board scans now combine: overlap 97.5 %, gap 0.039 mm, 0 % in empty space. The demo scans too (99 % and 98 %, gap 0.039 mm, turned 45° and 90°).
- The board was only tilted 3.4° and moved 12 mm between the two scans, so the combined scan adds little. To fill the shadows behind tall parts, turn the board 90° or 180° on the table; to see the sides of the parts, tilt it 20–30°.

## 2026-12-16: Calibration of 17:29 tilts the scans; a test calibration was installed

**Question:** after calibrating again at 17:29, the first Arduino scan came out kind of flat, the second had a large slant, and a scan of the calibration board was slanted too.

### What happened

- This time the board was tilted, but too far in some positions: 6–55°. Above about 40° the corners are seen at a steep angle and are found less exactly.
- The lens values came out with large errors: light 1.26 px, cameras 0.88 and 0.91 px (15 Dec: 0.71, 0.62, 0.63). All positions together: 1.43 px. Position 12 was 28 px off.
- Scans with it:

| Scan | What | Check | Table found |
|---|---|---|---|
| 17:29:44 | Arduino (dark: right camera only 26 of 255) | 0.102 | yes |
| 17:32:09 | Arduino | 0.093 | no |
| 17:32:43 | Allen key box | 0.075 | yes |
| 17:33:35 | calibration board | 0.182 | yes, but the board is tilted 2.43° against the table and flat to only 0.41 mm |

### Test calibration (installed at 17:52 with the user's yes)

The lens values of 15 Dec with the device positions from today's board positions (`cv2.stereoCalibrate` with `CALIB_FIX_INTRINSIC`), square 4.75 mm as in settings.ini, position 12 left out:

- left camera 99.0 mm from the light, turned 24.8°; right camera 105.8 mm, turned 25.1°; 204.5 mm apart
- all positions together 1.43 px (15 Dec: 0.85). The lens values of 15 Dec do not fit today's positions perfectly, but the scans below come out right.

| Scan | Calibration of 17:29 | Test calibration |
|---|---|---|
| 17:33:35 board | check 0.182, tilted 2.43°, flat to 0.41 mm | check 0.080; with square 4.61: tilted 0.37°, flat to 0.16 mm |
| 17:32:09 Arduino | check 0.093, no table | check 0.073, table found |
| 17:32:43 box | check 0.075 | check 0.043 |
| 17:29:44 Arduino | check 0.102 | check 0.051 |

- The 17:29 calibration is kept in `~/3D-Scans/old/2026-12-16 17-52-14 calibration.npz` (the 15:33 one is `old/2026-12-16 17-29-29 calibration.npz`).
- `calibration/check` in settings.ini was set to 0, so the next scan sets the new reference.
- **The board square is not settled:** settings.ini says 4.75 mm, the calibration of 15 Dec used 4.61 mm. Measure 10 squares with a ruler. A wrong square makes every size wrong by the same factor.

### Also changed: `scan3d.find_table`

The Arduino board covers most of the lit area. The table edge around it is thin and a little bent, and the board top is often flat to only 0.3 mm. With the test calibration, scan 17:32:09 just missed the 0.2 mm limit (score 531, 500 needed). `find_table` now tries 0.2 mm, then 0.3 and 0.4 mm. All four scans above then find a table. On a board that fills the lit area, the board top may be taken as the table (17:32:09: 57 % of the points within 0.3 mm of it).

### For the next calibration

- Tilt the board 20–35° in most positions, to every side (left, right, towards, away), never more than about 40°.
- Move it over the whole lit area, also the corners.
- The pictures must not be dark: use Find the best exposure first.

## 2026-12-16: Exposure over the cameras' whole range

**Request:** use the whole exposure range of the cameras, not only 1 to 12 frames of the light (8.3–100 ms).

- The exposure is now kept in microseconds (`cameras/exposure_us` in settings.ini). The old `cameras/exposure` (frames) is read once and then removed.
- `capture.Camera.exposure_range()` reads the camera's limits (`arv_camera_get_exposure_time_bounds`). The program uses what both cameras allow. A picture is awaited for 2 s plus the exposure.
- The slider on the Cameras page spans that range on a log scale. From one frame up it keeps to whole frames and shows their number; below one frame it warns in orange.
- **Find the best exposure:** whole frames only, from 1 frame up to 1 s (it used to stop at 100 ms). If one frame is too bright, it says to lower the brightness.
- **Scans and calibration refuse an exposure below one frame** (`ready_to_photograph`). Shorter times are only for looking at the live pictures.
- **Fast scan:** each card is shown at least one frame longer than the exposure. Above 242 ms it says that Fast scan cannot be used.
- **Why whole frames:** the light makes grey by switching its mirrors within each 8.33 ms frame. An exposure of part of a frame sees only some of the switching, so the grey stripes come out wrong. Published test with a 60 Hz projector: 0.152 rad RMS phase error at 2.5 ms.
- **Demo:** `demo.seen_grey` imitates a simple light (8 bit planes of 1, 2, 4 … 128 parts of a frame). There, a scan at half a frame fails ("left and right pictures do not fit together"), and a fast scan at half a frame gives a check value of 264 mm.
- **On the real light (16 Dec, 16:20 and 16:29):** the first version let Find go below one frame. With brightness 100 it set **130 µs**, pushed down by small shiny spots in the brightest 0.5 % of the picture. Calibration positions then got "wrong stripes" from both cameras. The program stored the 21 pictures in the light again and photographed once more, with the same result: that was the repeated photographing the user saw. In the pictures, the 1-wave stripes came out as sharp bands, and some pictures were cut in half where the light changed frames. So the program now keeps scans, calibration and Find to whole frames.
- When a position or a scan is photographed a second time, the program now says why ("The stripes look wrong. Storing the pictures in the light again …").
- Guide section 3.5 updated (still 24 pages).
- The board square in settings.ini changed from 4.61 to 4.75 mm on 16 Dec. It sets the scale of every measurement: it must be the measured size of one printed square.

## 2026-12-16: Board scans after the new calibration: "No flat table was found"

**Question:** after calibrating again, the Arduino board scans (15:33:28, 15:38:57) look wrong: "No flat table was found, so heights count from the farthest point." The same board scanned on 15 Dec (18:12:11) was right.

### What happened

- **The right camera turned, between 14:35 and 14:54.** Its picture of the lit area moved about 66 pixels to the left (about 2°) and stayed there. The left camera moved about 3 pixels.
  - Check value of the scans: 0.13 at 14:33, 0.46 at 14:35, 9–10 mm at 14:53 and 14:54.
  - The camera-window fix in `capture.py` is not the cause: it can shift the picture by 8 pixels at most, and both cameras would shift.
  - The old calibration on the 15:33 pictures gives a check value of 8.2 mm. Calibrating again was right.
- **The new calibration (15:24–15:33) measured the lenses badly.** The board was held nearly flat and near the middle:

| | 15 Dec calibration | 16 Dec calibration |
|---|---|---|
| positions tilted 20° or more | 9 of 13 (up to 35°) | 2 of 13 (most 6–18°) |
| part of the light picture covered by the board | 54 % | 44 %, nothing on the left side |

  - Without strongly tilted positions the lens values are poorly determined. They came out very different: picture centres moved 75–95 px, lens bending (k1, k2) 2.5 times larger, right focal length 5 % shorter, light focal lengths 2151/2138 instead of 2224/2224.
  - Flat surfaces then come out bent: the board top has a hump, +0.5 mm in the middle and −0.5 mm at the ends. 47 % of it lies within 0.2 mm of a plane; on 15 Dec it was 79 %.
  - `find_table` wants a plane with at least 10 % of the points within 0.2 mm and few points below it. The board fills most of the lit area, and the thin table edge around it is bent too, so no plane is found.

### Test (scratchpad only, the user's calibration file not changed)

The lens values of 15 Dec with the device positions from today's 13 board positions (`cv2.stereoCalibrate` with `CALIB_FIX_INTRINSIC`): errors 0.77 and 0.83 px, right camera 101.9 mm from the light (15 Dec: 104.1; new calibration: 96.7).

| Scan | New calibration | Test calibration |
|---|---|---|
| 15:33:28 board | check 0.119, no table, 47 % flat | check 0.073, table found, 76 % flat |
| 15:38:57 board | check 0.127, no table, 46 % flat | check 0.075, table found, 74 % flat |
| 15:37:40 washer | check 0.051, table | check 0.065, table |
| 15:37:54 box | check 0.058, table | check 0.084, table |
| 15:37:19 bracket | check 0.240, table | check 0.124, table |

If the lens rings (focus) were not touched, the test calibration is usable. The real fix is to calibrate again with the board tilted 25–35° in most positions, to every side, and moved over the whole lit area.

## 2026-12-16: "Scan images and calibration images have different sizes" and "Too bright"

**Question:** both messages appeared suddenly at 11:40. Why, and can the camera settings be restored?

### Picture size

- **What changed:** both cameras sent 1456 × 1088 pictures instead of 1440 × 1080. This is the whole sensor instead of the centred window.
  - The new pictures are the old view with 8 more pixels left and right and 4 more at the top and bottom.
  - The calibration (15 Dec, 13:15) and all scans up to 09:56 were 1440 × 1080. The first scan after the program was restarted at 11:40 was 1456 × 1088.
- **Who changed it:** not the scanner program. Neither the old nor the new version ever set the picture size; it used whatever the camera had. My tests ran in the demo without network access, so they could not reach the cameras.
  - The kernel log shows the rig being switched on at 09:52.
  - The cable of the camera at 192.167.2.30 was moved between the network ports f1, f2 and f3 several times between 10:10 and 11:39.
  - The camera at 192.167.1.24 on f0 was never unplugged, and it changed too. So the change came from software over the network, not from a power cut.
  - Another camera program is the likely cause. An OSM program was open at about 11:38 (`~/.config/OSM/Vizbot.conf`). This is not proven.
- **Fix in the program (16 Dec, not committed yet):** when the program opens a real camera, it now sets the picture window to the size of the calibration, centred on the sensor (`capture.Camera.window`).
  - This setting is not saved in the camera.
  - If the size is still wrong, the Scan button stays off with a message.
  - Tested with the Aravis fake camera, not with the real cameras.

### Too bright

- The light brightness was raised from 1 to 77 (settings.ini, 11:41).
- At f/5.6 and the shortest exposure (8 ms), the right camera then reaches 255 in 1 % of the white picture.
- Lower the brightness to about 40 and press **Find the best exposure**.
- Changing the brightness does not need a new calibration. Turning a lens ring can move the camera or the focus, so lower the brightness first.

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

### Fix of 16 Dec, 12:10 (the bracket)

- **Problem:** the scans 12:08:34, 12:09:52 and 12:10:19 combined into the bracket plus a flat 58 × 24 mm piece of the table.
  - Overlap was 55–57 % and the gap 0.11–0.12 mm.
  - The measured table is 1–1.6 mm too high in one corner (points up to 4 mm), and Combine cut only 1 mm above a flat table.
  - About half of each scan's "object" was table, and it was partly fitted table to table.
- **Fix:** `combine.table_surface` lays a curved (2nd order) surface through the lowest points, leaving out the object, and cuts 1 mm above it. The cut is more where the table points scatter more, at most 3 mm.
- **After the fix, same 3 scans:** overlap 74 % and 87 %, gap 0.054–0.067 mm, size 62.7 × 20.3 × 10.1 mm. The demo result is unchanged.

### Fix of 16 Dec, 14:00 (a scan turned the wrong way)

- **Problem:** the scans 13:53:07 (flat), 13:55:23 and 13:55:43 (tilted about 27° to each side) combined into a part 75.6 mm long, with the slotted end at both ends. The real part is 61.5 mm long.
  - The fit numbers looked good: overlap 94 % and 72 %, gap 0.055 and 0.063 mm.
  - The third scan was placed turned 180° end to end and moved 13.5 mm.
  - The part looks almost the same turned around: a long flat top and two similar long walls. The third scan showed the back wall, which no other scan showed. Turned around, that wall lay on the front wall of the second scan, so the wrong pose had as much overlap as the right one, and a smaller gap.
- **Fix:** `combine.Seen` and `in_empty_space`.
  - The light reached every measured point, so the space between the light and that point is empty.
  - The light sits straight above the origin of the table frame, at height H. H follows from `depth.tiff`, which holds the same light pixels as `surface.npz` in the same order: depth = axis · (corner − light). It is 195.3 mm on the real rig and 440 mm in the demo. In a few older scans it is 191 mm, because another plane was taken as the table; that does not matter, as each scan is checked in its own frame.
  - Every candidate pose is checked both ways: the share of this scan's points in space a fitted scan saw empty, and of the fitted scans' points in space this one saw empty.
  - Measured on these scans: right poses 0.1–2 %, wrong poses 17–53 %. The program's wrong pose: 18 %.
  - Of the candidates that fit, only those within 1 percentage point of the least empty-space share are kept; of these, the best overlap / gap² wins. A scan whose best pose has more than 20 % (`MAX_EMPTY`) is left out.
  - Combined scans have no `depth.tiff` and are not checked. `combined.txt` now also lists "in empty space".
- **After the fix, same 3 scans:** overlap 85 % and 75 %, gap 0.051 and 0.075 mm, 0.1 % in empty space, size 62.3 × 19.0 × 10.2 mm. The single hole in the top and the slotted end show once, with walls on both sides. The demo result is unchanged (150.7 × 92.8 × 24.02 mm, gap 0.039 mm, 0.0 %).
- **Limit:** a part that is exactly symmetric still fits either way, but then both ways give the same shape. A small difference that no scan sees against empty table (for example a feature hidden underneath) does not help; a clay mark still does.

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

1. On the Light page, raise the brightness step by step, for example 10, 20, 40, and press **Find the best exposure** each time. (Corrected on 16 Dec: 150–200 was too much. At f/5.6, 77 was already too bright for the shortest exposure of 8 ms.)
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

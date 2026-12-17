# Calibration of the rig

`calibration.npz` is the calibration the program has used on the rig since 16 December 2026, 17:52. It is a copy of `~/3D-Scans/calibration.npz`, made on 17 December 2026. The program does not read this copy: it always reads `~/3D-Scans/calibration.npz`.

## How it was made

- The lens values of both cameras and the light come from the calibration of 15 December 2026.
- The positions of the cameras and the light come from the board positions photographed on 16 December 2026, 17:23–17:29. There were 13 positions; position 12 was left out (error 28 px, the board was found wrongly).
- Board: 11 × 8 squares, square 4.75 mm (from settings.ini).
- The calibration of 17:29 itself tilted the scans: its lens values were wrong. This mix of both fixed that (see `ai.md`, 16 December).

## The rig

- Light XX3D-013, 200 mm above the table; lit area about 120 × 70 mm.
- Cameras: Basler acA1440-73gm, 6 mm lenses, f/5.6, pictures 1440 × 1080.
  - left: Basler-acA1440-73gm-41944119
  - right: Basler-acA1440-73gm-25040060

## What is in the file

| Name | What |
|---|---|
| `K0`, `d0` | left camera: lens values and distortion |
| `K1`, `d1` | right camera: lens values and distortion |
| `Kp`, `dp` | light: lens values and distortion |
| `R0`, `T0` / `R1`, `T1` | turn and shift between each camera and the light (mm) |
| `R01`, `T01` | turn and shift between the two cameras (mm) |
| `error0`, `error1`, `error` | lens errors: left 0.62, right 0.63, light 0.71 px |
| `error_together` | 1.43 px |
| `places`, `place_errors`, `place_left_out` | the board positions, their errors, and which were left out |
| `size`, `names`, `mirrored` | picture size, camera names, whether the light's pictures are mirrored (no) |

## Settings that belong to it

In `~/3D-Scans/settings.ini`:

```
[board]
columns=11
rows=8
square=4.75

[calibration]
check=0.09765625
```

## To use it again

1. Close the program.
2. Copy `calibration.npz` to `~/3D-Scans/calibration.npz` (move the file that is there to `~/3D-Scans/old` first).
3. Check the settings above in `~/3D-Scans/settings.ini`.
4. Start the program.

It is right only while the cameras and the light stay where they were. If a camera has moved or turned, calibrate again.

## Not in git

The photos of the board positions are in `~/3D-Scans/calibration` (13 positions × 21 pictures × 2 cameras, 164 MB). They are too big for git.

## Open question

The board square is 4.75 mm in the settings, but 4.61 mm was used on 15 December. If a measurement shows 4.61 mm, all sizes come out 3 % too large, and the calibration must be made again with that square size.

# 034: Reading the cross road's line in the side view

- **Date:** 2026-12-09
- **Status:** decided

## Decision

`axle_line_x` (turn step 7) works like this:
- It finds the cross road's dashes with a side-only colour test,
  `color.mask_side_yellow`. The test takes the yellow hue at saturation 60 or
  more, and needs each pixel to be at least 60 V brighter than its
  surroundings within 31 px (a white top-hat).
- Only dashes from 0.20 to 0.70 m out are used. The line through the most
  distinct dashes, at least 3, picks the cross road's own line.
- The reading is the mean forward distance of those dashes. It is None when
  that line is more than 6° off square.

Against hand-placed tape spots (+10, +5, 0 and −5 cm) the reading is within
0.6 cm. The tolerance was 1 cm, the same as step 6.

## Why

- **Colour test:**
  - `mask_yellow` misses the near dashes, which are pale (S 75-100, under its
    110).
  - `mask_dash` (Lab b*) passes the grass in the side view.
  - A plain lower saturation floor lets pale grass in. That grass has the
    same hue at S 60-75, and the webcam's auto exposure moves its brightness
    between V 140 and 215 from run to run, so no fixed V floor separates
    them. Grass isn't brighter than the grass around it; dashes stand far
    above the road.
  - The front camera's `mask_yellow` stays as it is.
- **The most dashes in line:** further out, other roads' lines are in view
  too. Blobs closer together than a dash is long count once. On a tape spot,
  pale grass specks 5-7 cm apart along a grass edge otherwise tied with a
  3-dash line and won.
- **Mean, not the line read at lateral 0:**
  - The plan was a line fit carried in to the robot's centre, so skew
    wouldn't matter.
  - At the tape spots, the fitted tilt drifted steadily with where the line
    sat in the view (+0.6°, 0, −0.9°, −1.5°). That is the ground fit bending
    towards the right edge, not the robot being off square.
  - Carrying the tilt 0.3-0.7 m in missed the −5 cm spot by 1.2 cm.
  - The mean is within 0.6 cm at every spot. It costs about 8 mm per degree
    of real skew. The robot comes in square, holding its road (and its IMU
    heading).
  - Also considered: a 1.5 cm tolerance, or recalibrating with more boards
    near the edge.
- **Tilt limit:**
  - While the robot pivots, the mean ran off to 8-26 cm while the line
    tilted 5-29°.
  - On approaches the tilt stays within 4°, so 6° blanks only the pivot.

## Affects

- **Code:** `perception/side_surface.py` (`axle_line_x`, `side_dashes`,
  `fit_axle_line`), `perception/color.py` (`mask_side_yellow`),
  `robot_types.SideResult.axle_line_x_m`.
- **Config:** `SIDE_YELLOW_*`, `SIDE_AXLE_BAND_M`, `SIDE_LINE_*` in `config.py`.
- **DESIGN.md:** Side camera, and turn step 7.
- **Coverage:** the line is read from about +30 cm down to −6 cm. At −10 cm
  only 2 dashes are left in the band, and the reading is None.
- **Assist (b), step 8:** it should act on the reading reaching 0, and fall
  back to `TURN_PIVOT_S_M` when the reading is None.
- **Not logged yet:** the loop log has no `axle_line_x_m` column. Step 8's
  course trials may want one.

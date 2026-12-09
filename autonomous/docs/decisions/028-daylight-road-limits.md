# 028: Daylight road limits: the clamp stays, ROAD_S_MAX split per camera

- **Date:** 2026-12-08
- **Status:** decided (P2c; amends 022: one road setting for both cameras)

## Decision

- **Road cut clamp:** stays at `ROAD_V_T_MIN` 60 / `ROAD_V_T_MAX` 170 for both
  cameras.
- **Road saturation limit, split per camera:** `ROAD_S_MAX` is the front
  camera's, raised from 90 to 110. `SIDE_ROAD_S_MAX` (90, unchanged) is the
  side camera's. `mask_road` takes `s_max`, and `make_side_masks` passes the
  side value. P4 retunes the side value for the new mount.
- **Colour check limit:** `COLOUR_CHECK_REJECT_MAX` goes from 0.85 to 0.3, now
  measured at 110. The check (decision 027) now warns of a lock as blue as the
  2026-12-08 ones, which have little margin left, instead of one that fails.

## Why

**The clamp.** The survey and compare_cuts were run on the eight daylight
recordings of 2026-12-08 (`run_20261208_153841` to `155916`).

- Raw Otsu was 74-249. It went above 170 only on 46 and 45 frames, in
  `153841` and `153951`: sun glare straight into the lens, the right half of
  the frame white for 1.5 s.
- On those frames raw Otsu finds a lane, but 5-36 cm off; the robot was
  really within about 3 cm. The clamp loses the lane there instead, which is
  the safer failure.
- Both glare stretches happened during CROSS, which doesn't use the lane.
- No cut gave a false cue on `test/data/seam/`.

**The saturation limit.** A bluer colour lock raises the blue-grey road's
saturation (027). Sweeping 90, 110 and 130 over every December recording
(`tools.compare_cuts.recording_stats`):

| Recordings | At 90 | At 110 |
| --- | --- | --- |
| `155850` / `155916` (missed their sign) | flare 4 / 10 frames, lane conf median 0.56 | flare 69 / 73, conf 0.81 |
| 12-01 runs, `172832`, `174235` (bluish) | conf median 0.43-0.71, flare 0-85 | conf 0.57-0.95, flare 40-98 |
| Every other run | — | unchanged or better |
| `test/data/seam/` | 0 false cues | 0 false cues |

At 110 the two failed runs come close to what correcting their colour gave in
027 (about 70 flare frames). 130 gained nothing and added about 30 crossing
and flare frames on `153841` and `153905`.

**Why split rather than raise both.** The side camera doesn't drop green
(its view of the cross road is greenish), and its grass sits at about S 86.
One shared raise would make that grass road.

**Tests.** At 110 the speckled crossing frames (BUILD_STATUS row 42) are
found without closing the holes, and the washed-out frame keeps its lane even
with the fixed cut of 146. Those two control cases are pinned to the 90 they
were measured at.

## Affects

- `config.py` (`ROAD_S_MAX`, `SIDE_ROAD_S_MAX`, `COLOUR_CHECK_REJECT_MAX`,
  clamp notes); `perception/color.py` (`mask_road`, `make_side_masks`);
  `test_perception.py`, `test_location.py`.
- DESIGN.md: lighting, `mask_road`, plan P2b / P2c / P4, configuration.
- BUILD_STATUS row 43 closed.
- Still to see on the robot: a run in daylight at 110. TUNE COLOURS' road
  taps still set the front value, `ROAD_S_MAX`.

# 033: Side camera ground calibration: a guided screen on perception's frames

- **Date:** 2026-12-09
- **Status:** decided (turn step 6)

## Decision

- The side camera gets one ground homography, `SIDE_GROUND_H`: upright side
  px (240 × 320, the frames side perception works on) to (forward_m,
  lateral_m) from the rear axle. It is fitted from board photos on a guided
  screen, `tools/side_calib_ui.py` (menu tile SIDE CALIB), or from the
  command line (`tools/calibrate.py side capture` and `side fit`), reusing
  the front fit (corners, leave-one-out errors, held-out check,
  `config_writer`).
- The screen is `calib_ui`'s `CalibApp` subclassed (`SideCalibApp`, in its
  own file): `CalibApp` has hooks for the spots, their wording, the fit and
  what APPLY writes, so both sessions share one flow. PLACE shows the live
  upright view beside a top-down map of the spots.
- `SIDE_CAM_X_M` is removed. The boards are measured from the rear axle, so
  the fit's forward distance already counts from it; nothing read the value.
- Done when the held-out board reads within 1 cm, mean corner error
  (`CALIB_SIDE_HOLDOUT_TOL_M`).
- Photos are taken at `SIDE_CAPTURE_SIZE` (768 × 1024 upright) and their
  corners scaled down to the 240 × 320 frames perception uses, where the fit
  is made. The live view searches a half-size frame.
- Spots are placed and measured as for the front, with the tape run out to
  the right along a mark of the rear-axle line (0 under the centreline): the
  board long side along the robot, the tape reading at its nearest row of
  inner corners, and how far its centre sits ahead or behind the tape. The
  fit takes the board's orientation from the photo.
- The letter-size board stays (owner's call). Spots (`CALIB_SIDE_POSITIONS`)
  fit the view: one close in (nearest row 29 cm, centre +0.08 m), two each
  at 36 and 42 cm (centres +0.03 to +0.14 m), and the check at 33 cm,
  +0.09 m. A 50 cm row was tried and dropped: a board centred on the axle
  ran off the rear edge of the view, and its rows were flattened to about
  25 px even at full size. The crossing line is read closer in.

## Why

- The pivot lands 0-1.4 cm from the junction centre today (decision 031), so
  the side reading has to be within about 1 cm to help.
- The guided screen (owner's call, after the command line was built) makes
  the board run easier: the map shows where each board goes, the live view
  shows when it is found, and a bad spot can be retaken from the results.
  A subclass in its own file keeps side branches out of the front's screens.
- The fit is made in perception's own frames, so nothing scales it before
  use. The photos can't be taken at that size: on 2026-12-09 a board 42-53 cm
  out was found in neither search at 240 × 320, but at 768 × 1024 by the full
  search (4 ms; the fast search missed it there too). With the live view
  searching half-size frames it was found in all 65 frames over 5 s.
- The view is narrow close in (from the first board, about: 20-24 cm along
  the robot, −2 to +20 cm from the rear axle; 31 cm at 36 cm out; 43 cm at
  52 cm out), so close to the robot the 22 cm board fits only centred about
  8 cm ahead. Turned down: a smaller side board (25 mm squares) that would
  reach the axle close in; the fit covers the last 2-3 cm instead.
- Measuring as for the front (owner's call, after a first try): one way to
  place and read a board for both cameras. The first side layout (long side
  out, the rearmost row measured from the axle mark, the centre read on the
  tape) was confusing to follow.
- Five fit boards rather than seven: a quicker session, at the cost of a
  thinner leave-one-out check. A mis-entered board also lifts its
  neighbours' scores (in the tests an 8 mm error shows 8.0 mm on the board,
  4-5 mm on two neighbours), so the worst row is the one to retake.
- Turned down: measuring `SIDE_CAM_X_M` (informational only); a side lens step
  up front (only if edge boards fit much worse); a `--side` mode inside
  `calib_ui.py` (side branches through the front's screens).

## Affects

- `tools/calibrate.py`, `tools/side_calib_ui.py`, `tools/calib_ui.py`,
  `tools/menu.py`, `config.py`, `test/test_calibrate.py`,
  `test/test_side_calib_ui.py`, `test/test_tools_menu.py`.
- DESIGN.md: turn step 6, Side camera, Side camera calibration, the
  configuration table, the tools table and menu, open questions.
- Measured 2026-12-09 (`calibration/side_20261209_171647`, robot and boards on
  the floor): check board 2.9 mm average, 5.1 mm worst: PASS (10 mm). Fit
  boards against a fit without each: 3.8, 3.0, 5.6 mm (29 and 36 cm out),
  8.7, 7.0 mm (42 cm); no board shows a consistent offset, so the misses are
  the lens's bend towards the edges of the view, not mis-measured spots. The
  front's 3 mm warning flags them; under the 10 mm target, so no side lens
  step. Applied as `SIDE_GROUND_H`.

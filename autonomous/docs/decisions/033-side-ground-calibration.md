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
- Corners are found on the 240 × 320 frames perception uses; the 1024 × 768
  capture is the fallback if the board isn't found on them.
- Spots (`CALIB_SIDE_POSITIONS`): five fit boards in two rows beside the
  robot, 34 and 48 cm right of the centreline, −0.10 to +0.10 m ahead of the
  rear axle, and one check board at −0.03 m, 40 cm out. They are measured with
  a tape laid out along a mark of the rear-axle line.

## Why

- The pivot lands 0-1.4 cm from the junction centre today (decision 031), so
  the side reading has to be within about 1 cm to help.
- The guided screen (owner's call, after the command line was built) makes
  the board run easier: the map shows where each board goes, the live view
  shows when it is found, and a bad spot can be retaken from the results.
  A subclass in its own file keeps side branches out of the front's screens.
- Perception's own frames carry no scaling step between the fit and its use.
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
- Still to measure: `SIDE_GROUND_H` on the robot.

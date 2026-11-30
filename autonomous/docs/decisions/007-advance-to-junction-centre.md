# 007: Advance to the junction centre on the location service's s

- **Date:** 2026-11-30
- **Status:** decided

## Decision

- After DECIDE chooses LEFT or RIGHT, the robot advances (`hold_steer` on
  `road_yaw`, `APPROACH_SPEED`) until the location service's s reaches 0, then
  pivots.
- A new **time** cap, `TURN_ADVANCE_MAX_S` (proposed name), bounds the advance.
  `ADVANCE_AFTER_LINE_S` is not reused: it was measured from the crossing line
  passing `STOP_LINE_Y_FRAC`, a cue removed in Quiz 3.
- Start value 4.0 s, marked as a start value, not measured. Its comment in
  `config.py` says it comes from 0.65 m at the slower 0.235 m/s plus a margin,
  so it is easy to retune.
- If the cap runs out before s reaches 0: SAFE_STOP "advance did not reach the
  junction centre", as for the turn timeout (010).

## Why

- s = 0 is the junction centre at the rear axle: the location service sets
  `s = -crossing_dist_m`, the distance from the rear axle to the crossing
  road's centre line, which runs through the centre (the junction is a plus);
  `FRONT_BANDS` distances are measured from the rear axle. The rear axle is the
  pivot point, so pivoting at s = 0 leaves the robot on the new road's line.
- The front camera's last crossing-line fix is at s ≈ -0.66 m; from there to
  the centre s comes from dash odometry. Against the tape (recordings/truth_1,
  truth_2; robot pushed slowly and held at each 0.1 m; side fixes off, as on
  the new mount until re-measured):

  | Tape s (m) | -0.70 | -0.50 | -0.30 | -0.20 | -0.10 | 0.00 |
  | --- | --- | --- | --- | --- | --- | --- |
  | truth_2: estimate - tape (cm) | +0.9 | -0.6 | -2.5 | -2.0 | -4.2 | -6.4 |
  | truth_1: estimate - tape (cm) | +0.4 | +1.7 | +1.1 | -1.2 | -0.8 | -2.3 |

  The dashes undercount through the junction, so when the estimate reaches 0
  the axle is really about 2-6 cm past the centre. Two runs only, pushed by
  hand; accuracy while driven is not measured.
- Time, not distance: a distance cap counted on s never runs out when dash
  odometry stops (s then holds).
- The start value: the advance runs from DECIDE at the start of the PAUSE zone
  (009), s = -0.65 m (`ZONE_BOUNDS_M`, tape-measured), to s = 0: 0.65 m.
  `SPEED_MPS_PER_UNIT` = 0.926 is measured (steering test, confirmed by the
  2026-11-15 23:03 session: 0.30 m/s at 0.3), giving 2.3 s at `APPROACH_SPEED`
  0.3. On the mat the 2026-11-15 run log gave 0.235 m/s at 0.3 (2.8 s), and
  after a PAUSE the robot starts from rest; 4.0 s is about 1.4x the slower
  figure.

## Affects

- `behavior/state_machine` (TURN advance phase), `control/command.drive_for_state`.
- Config: `TURN_ADVANCE_MAX_S` (new). `ADVANCE_AFTER_LINE_S` and
  `ADVANCE_AFTER_OPENING_S` are retired.
- To measure: the advance time on the course (loop log, DECIDE to s = 0), and
  the pivot position against the tape in the turn trials. Assist (b)
  (`axle_line_x`, 002) is the planned fix if 2-6 cm is too much.

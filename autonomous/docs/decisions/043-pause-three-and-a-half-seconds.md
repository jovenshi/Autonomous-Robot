# 043: A PAUSE holds 3.5 s

- **Date:** 2026-12-13
- **Status:** decided (the owner's call)

## Decision

`STOP_HOLD_S` = 3.5 s (was 3.0), so the pause a judge times sits inside the
final's scoring-sheet window of 3-5 s.

## Why

- The loop logs' seven pauses (`run_20261209_001914`, `002340`,
  `run_20261210_160917` (two), `165205`, `170607` (two)) held the speed
  command at 0 for 3.00-3.03 s, then CROSS at 0.3. The robot coasts briefly
  after the command drops and starts after the motor dead time and lag
  (0.054 + 0.07 s), so the pause a judge sees is about 3.0 s: on the edge of
  the window. 3.5 s leaves about 0.4 s to the lower bound and 1.4 s to the
  upper.
- The gyro drift window still fits: `IMU_DRIFT_SETTLE_S` + `IMU_STILL_S` =
  0.5 + 2.0 = 2.5 s < 3.5 s (1.0 s spare), so each pause still gives one drift
  reading; a second would need 4.5 s.

## Affects

- `config.STOP_HOLD_S`; DESIGN.md: the behaviour configuration table, the
  turn service's entry step.
- `test_imu.py::test_drift_window_fits_inside_stop_hold` checks the window
  against the value; `test_drive_junction.py` times its pauses from it.
- Still to check on the robot: the pause timed with a stopwatch, or from a
  recording, from the wheels stopping to moving again.

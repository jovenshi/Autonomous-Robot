# 006: Handoff from a turn back to lane following

- **Date:** 2026-11-30
- **Status:** decided (open: the IMU tolerance, the response when only the IMU
  check fails, REACQUIRE's failure when the lane never locks)

## Decision

- TURN ends when `turn_done` says the pivot is finished, then REACQUIRE.
- REACQUIRE hands back to LANE_FOLLOW after `REACQUIRE_FRAMES` (5) loops in a
  row in which all of these hold:
  - fresh front lane conf ≥ `REACQUIRE_CONF` (0.6);
  - |front heading error| < `TURN_HANDOFF_DEG`;
  - IMU yaw within a tolerance of the turn's target (`road_yaw` ± 90° set at
    the start of the turn).
- REACQUIRE needs a defined failure if the lane never locks.

## Why

- The lane checks alone can't catch a wrong branch: the robot lines up with
  whichever lane it took, so its heading error to that lane is small. The IMU
  says whether the robot faces the direction the sign asked for.
- The brief asks for "a clear outcome": the controller must know when the turn
  can't be finished.
- Today the lane-lost timeout (`LANE_LOST_TIMEOUT_S`, 0.5 s → SAFE_STOP "lane
  lost") covers REACQUIRE only when there is no lane at all. A lane seen at low
  conf (above 0, below `REACQUIRE_CONF`), or a confident lane that fails the
  IMU check, keeps REACQUIRE going with no limit.

## Affects

- `behavior/state_machine._on_reacquire`, `control/turn_controller.turn_done`.
- Config: the IMU tolerance (reuse an existing value or add one) and a
  REACQUIRE limit, both to be agreed.
- DESIGN.md, "Turn service": completion-update rule and failure table.

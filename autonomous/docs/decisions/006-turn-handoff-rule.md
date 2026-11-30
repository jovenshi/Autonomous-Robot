# 006: Handoff from a turn back to lane following

- **Date:** 2026-11-30
- **Status:** decided

## Decision

- TURN ends when `turn_done` says the pivot is finished, then REACQUIRE.
- REACQUIRE hands back to LANE_FOLLOW after `REACQUIRE_FRAMES` (5) loops in a
  row in which all of these hold:
  - fresh front lane conf ≥ `REACQUIRE_CONF` (0.6);
  - |front heading error| < `TURN_HANDOFF_DEG` (15°);
  - IMU yaw within `TURN_HANDOFF_DEG` of the target: `road_yaw` ± 90° set at
    the start of a turn, or `road_yaw` itself after CROSS, so the same rule
    covers every junction. `TURN_HANDOFF_DEG` is reused; no new value.
- **Wrong branch:** the lane checks pass but the IMU check fails for
  `REACQUIRE_FRAMES` loops in a row → SAFE_STOP "wrong branch".
- **Lane never locks:** `REACQUIRE_TIMEOUT_S` (new) of driving time in
  REACQUIRE, judging pauses not counted (as `CROSS_TIMEOUT_S`) → SAFE_STOP
  "lane not reacquired". It applies in every mode, the intersection quiz
  included. Start value 5.0 s, marked as a start value (generous: REACQUIRE
  needs only 5 loops, 0.17 s, once the lane is in view; no logged run has a
  REACQUIRE to measure).
- The loop log records how long each REACQUIRE lasted, so the timeout can be
  measured later.

## Why

- The lane checks alone can't catch a wrong branch: the robot lines up with
  whichever lane it took, so its heading error to that lane is small. The IMU
  says whether the robot faces the direction the sign asked for. Waiting
  `REACQUIRE_FRAMES` stops a single bad sample from stopping the robot.
- The lane-lost timeout (`LANE_LOST_TIMEOUT_S`, 0.5 s → SAFE_STOP "lane lost")
  covers REACQUIRE only when no lane is seen at all. A lane seen at low conf
  kept REACQUIRE going with no limit; the brief asks for a clear outcome.

## Affects

- `behavior/state_machine._on_reacquire`, `control/turn_controller.turn_done`.
- Config: `REACQUIRE_TIMEOUT_S` (new, start value 5.0 s).
- `loop_log.py`: a REACQUIRE duration column.
- Intersection quiz: a run that never relocks after CROSS now ends in
  SAFE_STOP instead of creeping on in REACQUIRE.
- DESIGN.md, "Turn service": completion-update rule and failure table.

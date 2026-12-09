# 030: Assist (a): the last pivot may end on the front camera's view of the new line

- **Date:** 2026-12-08
- **Status:** decided (turn step 5; off by default)

## Decision

- **When it ends a pivot:** with `TURN_FRONT_ASSIST_ENABLED`, the last pivot
  ("pivot": the right turn's only pivot, the left turn's last 15°) also ends
  once it is within `TURN_HANDOFF_DEG` of the target and the front lane is
  lined up (conf ≥ `TURN_HANDOFF_CONF`, heading error under
  `TURN_HANDOFF_DEG`). That has to hold for `TURN_SETTLE_FRAMES` loops in a
  row, so one stray frame can't end it.
- **What it leaves alone:** the left turn's pivot 1 never uses the assist.
  REACQUIRE's checks (decision 006) still decide the handoff to LANE_FOLLOW.
- **One lane check:** `lane_lined_up` is the check shared by REACQUIRE's
  handoff, the assist and `vision_turn_steer`; each had its own copy.
- **No new values:** `TURN_HANDOFF_DEG`, `TURN_HANDOFF_CONF` and
  `TURN_SETTLE_FRAMES` are reused.
- **Default:** the flag stays off until course trials compare it with the
  baseline.

## Why

The user asked for the turn to finish as soon as it is nearly complete and
the new line is found (2026-12-08). This matches the staged design (002).

Closed-loop sim (`test_drive_junction.run_turn`, carried on into
LANE_FOLLOW), assist off → on:

| Case | Pivot to LANE_FOLLOW | At the handoff |
| --- | --- | --- |
| Right turn | 1.37 → 1.07 s | the pivot ends about 6° short, still turning at about 75°/s |
| Left turn | 0.83 → 0.27 s | the last pivot ends almost at once, about 13° short |
| Right turn, 5° road_yaw error | — | finishes on the road the camera sees, not on the wrong target |

Lane following then turns the robot the rest of the way. Two seconds on, the
robot sits within 2 cm of where the baseline is.

## Affects

- `control/turn_controller.py`, `behavior/state_machine.py` (`_turn_pivot`,
  `_on_reacquire`), `config.TURN_FRONT_ASSIST_ENABLED`; tests in
  `test_control.py` and `test_drive_junction.py`.
- DESIGN.md: turn phases, staged design, functions, plan step 5,
  configuration.
- To compare on the course: pivot time, heading and offset at the handoff,
  and the first second of lane following, with the flag off and on. On the
  practice mat the camera can't see the new line after a left turn, so there
  only right turns test it.

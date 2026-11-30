# 019: Turn faults: IMU lost, no road direction, position lost

- **Date:** 2026-11-30
- **Status:** decided

## Decision

- **IMU lost mid-turn** (missing or `valid = False`): SAFE_STOP "IMU invalid".
  `vision_turn_steer` stays in the code but is not used until it has been
  tested like an assist.
- **No road direction:** at TURN entry, SAFE_STOP "no road direction" only if
  `road_yaw` was never anchored this run. An old anchor is fine:
  `ROAD_YAW_STALE_S` (5 s) only raises the ROAD_YAW_STALE health warning and
  never makes `road_yaw` invalid (checked: `RoadYawTracker.get` is invalid only
  before the first anchor; `ROAD_YAW_STALE_S` is read only by
  `estimation/health.py`). A PAUSE hold (3 s) plus the advance (up to 4 s)
  passes 5 s with no new anchor, and drift is measured while stopped.
- **Junction pass lost during the advance** (s becomes None): SAFE_STOP
  "junction position lost".

## Why

The brief: when heading data is missing, reject completion and report the
defined fault, and every turn must end in a clear outcome. The vision fallback
has never run on the robot, so it would add an untested path.

## Affects

- `behavior/state_machine` (`_check_safety`, `_enter(TURN)`, `_on_turn`).
- Evidence plan: every course run starts far enough before the first junction
  for `road_yaw` to anchor.
- DESIGN.md: Failure outcomes; turn step 3.

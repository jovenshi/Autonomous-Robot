# 049: Recovering from a disruption instead of stopping

- **Date:** 2026-12-14
- **Status:** decided (the owner's call: options A and C; the shape, a new State SEARCH); A's standing still superseded by 059 (SEARCH holds `road_yaw` first)

## Decision

- **A, searching for a lost lane:** in LANE_FOLLOW and REACQUIRE, with a
  fresh, valid IMU and `road_yaw` anchored this run, a lane lost for
  `LANE_LOST_TIMEOUT_S` enters a new state, SEARCH, instead of SAFE_STOP:
  stopped, it pivots in place to face `road_yaw` (`turn_steer`, `turn_done`, as
  the turns do), then waits. The lane confident again for a few frames →
  LANE_FOLLOW, the lane controller reset. Not back within a limit (5.0 s, a
  start value: the owner's policy, not a measurement) → SAFE_STOP "lane lost".
  Without a fresh IMU or `road_yaw`: SAFE_STOP "lane lost" as before.
  APPROACH, CROSS, TURN and FINISHED are unchanged. Spoken "Searching for the
  lane" and "Lane found"; SEARCHING shown.
- **C, a lower `RECOVER_DEG`:** waits for measurement 2. The loop log gains
  `yaw_off_road_deg` (IMU yaw minus `road_yaw`) and `tools/weave_report.py`
  reports its spread on straights; `RECOVER_DEG` stays 20° until then.

## Why

- The final's Station 3 scores Disruption Recovery (10 points): "After an
  external disruption, robot returns to center in a reasonable time, recovers
  smoothly, and settles without repeated over-correction or oscillation."
  Zero for absent or unsuccessful behaviour, so a SAFE_STOP scores zero.
- Today a lane lost for 0.5 s in a lane state stops the robot. The recovery
  pivot catches only a heading more than `RECOVER_DEG` (20°) off `road_yaw`,
  and by the front bands' geometry (not measured) the line leaves every band at
  about 16°: a knock of 16-20° stops it. 15 "lane lost" stops in the logs,
  none from a deliberate push; dropouts that came back lasted at most 0.70 s.
- A never drives without the line in view; it recovers any heading knock and
  a sideways push small enough that the line is in view once facing the road
  (about 0.17-0.38 m by the bands, to measure with the push test), or a judge
  putting the robot back.
- **A new State over the recovery pivot:** the pivot is recomputed each loop
  from the angle, the search is latched with its own timer and exit; the state
  is the one motion selector (decision 012), and the loop log's `state` column,
  `STATE_PHRASES` and the behaviour box carry it with no new field.
- **Turned down:** B, a sideways search drive (drives blind towards the mat's
  edge; the side camera tells only a push to the left), unless the push test
  shows pushes usually beyond the view's reach.
- **No ±180 wrap on the new column:** the IMU's yaw and `road_yaw` are both
  unwrapped degrees, so their difference is already the true angle; there is
  no wrap helper to reuse (`hal/imu.py` wraps inline).

## Affects

- PR 1: `loop_log.py` (`yaw_off_road_deg`), `main.py`, `tools/weave_report.py`;
  DESIGN.md (LoopLog, open questions).
- PR 2: `robot_types.State.SEARCH`, `behavior/state_machine.py`,
  `control/command.py`, `config.py` (the search limit, `STATE_PHRASES`),
  `ui/panels.py`; DESIGN.md (the state table, Sensor errors).
- To measure: the spread of `yaw_off_road_deg` on straights (sets
  `RECOVER_DEG`), and the push test (where the lane really drops, sideways and
  turned, moving and stopped).

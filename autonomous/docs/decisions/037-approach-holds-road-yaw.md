# 037: APPROACH holds road_yaw once the lane goes weak

- **Date:** 2026-12-09
- **Status:** decided

## Decision

In APPROACH, once the fused lane conf drops below `LANE_CONF_WARN` (0.4),
the robot steers `hold_steer` on `road_yaw` at `APPROACH_SPEED` until
APPROACH ends (DECIDE, or ENTERING in the quiz), as CROSS and the turn's
advance already do. The hold is latched for the rest of that APPROACH, and
the lane-lost stop doesn't apply while it holds. It needs a fresh, valid IMU
and an anchored `road_yaw`; without them APPROACH keeps lane control.
"APPROACH: holding road_yaw (lane conf …)" is printed when it starts.

## Why

- **T-junctions:** with no road straight on, the front camera's far bands see
  grass beyond the cross road. In `run_20261209_231454` (circle of right
  turns), the T-junction's approach had lane conf 0.28 or 0 from s −0.88,
  with readings of −1.4 to +2.8 m lateral and ±1.1 rad heading. The lane
  controller steered on them (and held its last steer at conf 0): yaw wove
  between −82° and −92°, the conf-scaled speed crawled (12 cm in 1.8 s), and
  the pivot started 4.3° off the road. The other three approaches kept conf
  0.7-0.95.
- **Threshold:** over every APPROACH row in the December logs, about half the
  readings below conf 0.4 put the robot more than 10 cm off the line
  (impossible on the road); from 0.4 up, 3 of about 1,850. `LANE_CONF_WARN`
  is already 0.4 and means "lane weak", so it is reused.
- **Latched (user's choice):** the lane flickered between 0 and 0.28, with
  odd readings at 0.41-0.56; switching per loop would hand control back and
  forth. The last ~0.3 m has no lateral correction; `road_yaw` keeps the
  robot parallel to its road.
- **Also considered:** holding only while conf is under 0.4 (corrects lateral
  error if the lane comes back, but can switch every frame).

## Affects

- **Code:** `behavior/state_machine.py` (`approach_hold`,
  `_update_approach_hold`), `control/command.py` (`drive_for_state`).
- **Tests:** `test_drive_junction.py` (latch, lane lost while holding, cleared
  after APPROACH, no hold without a valid IMU), `test_control.py`.
- **DESIGN.md:** the state table (APPROACH), configuration (`LANE_CONF_WARN`).
- **Course check** (`run_20261209_232624`, the circle's T-junction): the hold
  began at s −0.92; yaw stayed within 0.6° (−178.7° to −178.1°) for 0.87 s
  at speed 0.3, steer within ±0.004, and the pivot began at the heading held
  before the hold (last run: 4.3° off, 1.8 s for the last 12 cm). The next
  junction's sign was missed because this branch doesn't have decision 036
  (its pass started at −0.81).

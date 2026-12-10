# 024: DRIVE reads signs from s = -1.3 m and holds the vote until DECIDE

- **Date:** 2026-12-05
- **Status:** superseded by 038 (when DRIVE reads signs and when the held sign clears)

## Decision

- In DRIVE, signs are read from `SIGN_READ_START_M` = -1.3 m (rear-axle s,
  start value) until DECIDE, in LANE_FOLLOW and APPROACH. Where a pass starts
  later than -1.3 m, reading starts with the pass.
- The newest voted sign of the pass (not NONE) is latched and used by DECIDE,
  including the DECIDE after STOP_HOLD. The latch clears when the pass ends
  or is lost, and on a new run.
- `ZONE_BOUNDS_M` is unchanged: the quiz zones were taped and are judged.
  QUIZ_INTERSECTION and QUIZ_SIGNS read signs as before.

## Why

Reading only from APPROACH (READ_SIGN at -0.93 m) was too late: the sign
can be out of view by then, so DECIDE would fall back to `DEFAULT_ACTION`.
`SignVoter` clears its sign `SIGN_CLEAR_FRAMES` after it leaves the view,
before DECIDE at -0.65 m, so the vote must be held.

- `signs_left_1` (still at -1.10): the LEFT sign's box touches the view's
  edge and is read on 219 of 600 frames. `signs_right_1` at -1.18: 600 / 600.
- On the robot, 2026-12-05, still, LEFT sign (`recordings/signcheck_left_110`,
  `signcheck_left_130`): at -1.10 (located -1.09) 150 / 150 frames but the
  box at x = 0; at -1.30 (located -1.27 to -1.29) 150 / 150 with the box
  74 px from the edge. -1.1 was the proposal and was turned down as too late.
- Where passes start (`LocationTracker` with the row 42 fix): -1.34 m from
  the flare on `run_20261201_210216`, `210251` and both quiz passes, -1.26
  on `211550`, -1.05 on `211613`. Earlier than about -1.3 the pass hasn't
  started, so there is no s to read from.

## Affects

- `config.SIGN_READ_START_M`; `behavior/state_machine.Behaviour`
  (`_latch_sign`, `_reading_signs`, `_set_sign_flag`, `_decide`).
- DESIGN.md: run modes (when signs are read), configuration table.
- Driving, 2026-12-05 (`recordings/run_20261205_170355`, loop log
  `logs/run_20261205_170347.csv`; DRIVE from s = -1.27 at speed 0.29, LEFT
  sign): LEFT read on all 42 frames while the sign was in view (box x 74 to
  15), NONE once it left. The vote held LEFT from s = -1.24 to -0.85, the
  voter dropped it, and DECIDE at the PAUSE zone (-0.64) still acted on LEFT
  (SAFE_STOP "turn not built", as designed until turn step 2).

# 051: Lane Centering drives DRIVE's path, straight through every junction

- **Date:** 2026-12-15
- **Status:** decided (the owner's spec for Station 3)

## Decision

- `RunMode.LANE_CENTRE` runs on DRIVE's path: `robot_types.DRIVE_MODES` =
  DRIVE, LANE_CENTRE, used by the state machine (APPROACH and DECIDE at each
  junction) and the announcer (action phrases).
- DECIDE in LANE_CENTRE passes `choose_action` a STRAIGHT sign whatever was
  read, so every junction is CROSS, an empty one too (DRIVE's
  `DEFAULT_ACTION` would turn right). Signs are never read in it.
- No judging pause. Each zone is shown, spoken and printed, and the action
  phrases (`STATE_PHRASES`) are spoken, as in DRIVE.
- APPROACH's hold (037), SEARCH (049), the recovery pivot and FINISHED are
  shared code with no mode check, so they behave as in DRIVE.

## Why

- Station 3 scores lane centring, recovery and the end mat, with audio on
  "current behavior, recovery actions, and end-of-course detection". The
  owner chose straight on at every junction with no sign reading.
- The least new code: three DRIVE checks become `in DRIVE_MODES`, one line in
  `_decide`, one in the sign flag. Forcing STRAIGHT at DECIDE, not only
  switching reading off, also covers an empty junction and a stray vote.
- `DRIVE_MODES` lives in `robot_types.py`, next to `LANE_STATES` and
  `WAITING_STATES`, as both processes need it.
- Known: at 0.3 with no judging pause some zone phrases are replaced unspoken,
  as decision 047 found for DRIVE; action phrases still go first.

## Affects

- Code: `robot_types.py` (`DRIVE_MODES`), `behavior/state_machine.py`
  (`_NO_START_MODES`, `_on_lane_follow`, `_on_approach`, `_decide`,
  `_set_sign_flag`), `ui/announcer.py`.
- Tests: `test_lane_centre.py` (new), `test_operator.py`, `test_lane_search.py`
  (`run_straight` takes a mode), `test_sign_quiz.py`.
- DESIGN.md: Data types, Run modes and the state table, Spoken.
- BUILD_STATUS row 49 fixed.
- To check on the robot: phrases timely at 0.3 on a Station 3 lap.

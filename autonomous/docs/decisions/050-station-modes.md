# 050: One controller mode per final station

- **Date:** 2026-12-14
- **Status:** decided (the owner's layout, names and keys)

## Decision

- **Two new modes:** `RunMode.MANUAL_COURSE` (Station 2, "Manual Course",
  `UiCommand.MODE_MANUAL`) stays in IDLE: START is ignored, the robot is
  driven by hand, no signs are read and there is no location.
  `RunMode.LANE_CENTRE` (Station 3, "Lane Centering", `UiCommand.MODE_LANE`)
  drives on DRIVE's path with no signs read and every junction straight on
  (DECIDE always CROSS), with no judging pause.
- **PS5:** Triangle = RECORD (record and START; again: STOP). D-pad Left =
  Manual Course, Up = Lane Centering, Right = DRIVE (Stations 4 and 5), Down =
  Sign Reading. Circle and Square do nothing. The intersection quiz is on the
  keyboards only (2).
- **Keys:** display keyboard and terminal 1 Drive, 2 Intersection, 3 Signs
  (unchanged), 4 Manual Course, 5 Lane Centering.
- Modes still change only in IDLE; hand driving works in IDLE in every mode.

## Why

- The final has one mode per station; picking it on the pad, the operator
  needs neither the screen nor the terminal.
- New keys 4 and 5 keep the old ones; renumbering by station was turned down.
- The names follow the sheets' titles; code keeps "centre".
- Until Lane Centering's driving is built (plan step 2) START is ignored in it,
  as in Sign Reading: without it, today's code would run the quiz's branches
  without the judging pause (BUILD_STATUS row 49).
- Manual Course has no location, as Sign Reading: Station 2 scores the driving
  only.

## Affects

- Code: `robot_types.py` (`RunMode`, `UiCommand`), `config.py`
  (`PS5_BUTTONS`, `MODE_LABELS`), `behavior/state_machine.py`
  (`_MODE_COMMANDS`, `_NO_START_MODES`, `_NO_LOCATION_MODES`), `ui/link.py`,
  `ui/screen.py` (`MODE_KEYS`), `main.py` (`_KEYS`, help).
- Tests: `test_quiz3_types.py`, `test_operator.py`, `test_record_manual.py`,
  `test_sign_quiz.py`.
- DESIGN.md: Data types (enums), Run modes, Display and operator controls,
  Configuration (`PS5_BUTTONS`).
- To check on the robot: each D-pad direction and Triangle.

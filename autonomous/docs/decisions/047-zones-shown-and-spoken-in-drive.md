# 047: Zones are shown and spoken in DRIVE

- **Date:** 2026-12-14
- **Status:** decided; the speech part superseded by 052 (DRIVE speaks Entering and Exiting only)

## Decision

In DRIVE, as in the intersection quiz, each zone of a junction pass is shown in
the banner, spoken and printed: `main.control_step` sends `Behaviour.location`
to the display and the terminal report in every mode (it is None in Sign
Reading). Every zone is spoken, not only those the final's sheet names. DRIVE
keeps no judging pause, and the announcer stays one phrase at a time.

## Why

- The final's Station 4 sheet scores Location and Lane in each sign run (the
  owner; the sheet itself is not in `docs/course/`), and the runs are driven
  in DRIVE; until now DRIVE placed the robot (decision 008) but said
  nothing about where.
- Every zone first, the owner's choice: fewer phrases can be chosen once it
  has been heard on the course.
- **Known pile-up:** with no judging pause the phrases (1.0-1.8 s rendered)
  outlast the short zones. Simulated straight pass at 0.3 with the robot's
  WAVs (`test_drive_run_crosses_a_straight_junction`'s run): Read the sign,
  Pause zone (0.3 s late) and Entering (1.3 s late) are spoken; Turn zone and
  Exiting are replaced while waiting; Continue is spoken. A turn's pivot
  stops the robot in the TURN zone, which leaves more time there.
- **Options if it is too much:** speak only the zones the sheet names; or
  shorter phrases for DRIVE.

## Affects

- Code: `main.py` (`control_step`), comments in `ui/link.py`, `ui/panels.py`,
  `behavior/state_machine.py`.
- Tests: `test_drive_junction.py::test_drive_run_crosses_a_straight_junction`
  (printed, shown and spoken in DRIVE, no pause); `run_quiz` takes a display
  queue.
- DESIGN.md: Run modes (DRIVE row), Display and operator controls (Spoken).

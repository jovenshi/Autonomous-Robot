# 057: Drive with Pauses, on Square

- **Date:** 2026-12-15
- **Status:** decided (the owner's mode, name, button and turn rule)

## Decision

- **A new mode,** `RunMode.DRIVE_PAUSED`, "Drive with Pauses": DRIVE (signs
  read and acted on, in `DRIVE_MODES`) with the intersection quiz's judging
  pause of `ZONE_PAUSE_S` at each zone change while moving.
- **No pause starts in TURN.** On a turn it stops at Read the sign, Pause zone
  and Continue travel; Entering, Turn zone and Exiting are shown and spoken
  as it turns. A straight pass stops at all six.
- **The Pause zone's stop** is set in the step that runs DECIDE, so it now
  lasts through DECIDE (it was cleared there) and runs on into the next
  state. In TURN's advance, `TURN_ADVANCE_MAX_S` counts driving only
  (`_moving_s`, as CROSS and REACQUIRE already do). At a PAUSE sign it runs
  inside STOP_HOLD's 3.5 s.
- **Speech:** every zone, as in the quiz; actions as in DRIVE, without "Lane
  reacquired" (`DRIVE_SILENT_STATES`, decision 056).
- **Picked with** PS5 Square (`MODE_DRIVE_PAUSED`), key 6 on the display
  keyboard and the terminal.

## Why

- The owner wants DRIVE's course with a stop at each zone, "basically the
  same as the intersection quiz", which only goes straight.
- **No pause in TURN, the owner's choice:** TURN's pivot timeouts and the left
  turn's timed diagonal run on the clock, so a pause there would safe-stop a
  turn or cut the diagonal short. Making every turn timer pause-aware was
  turned down, to leave the measured turn alone. The advance cap is the one
  exception: without it, the Pause zone's stop plus a right turn's 0.57 m
  advance at 0.235 m/s (2.4 s) would pass 4.0 s.
- Keeping a pause through DECIDE, and the advance cap counting only driving,
  change nothing in DRIVE, which never pauses: there `_moving_s` equals the
  time since TURN entry.
- Square was free (decision 050); every D-pad direction is taken.

## Affects

- Code: `robot_types.py` (`RunMode`, `UiCommand`, `DRIVE_MODES`),
  `config.py` (`PS5_BUTTONS`, `MODE_LABELS`), `behavior/state_machine.py`
  (`_MODE_COMMANDS`, `_JUDGING_PAUSE_MODES`, `_update_pause`, `_enter`,
  `_turn_advance`, `_set_sign_flag`), `ui/announcer.py`, `ui/screen.py`
  (`MODE_KEYS`), `ui/link.py`, `main.py` (`_KEYS`, help).
- Tests: `test_drive_paused.py` (new), `test_quiz3_types.py`,
  `test_operator.py`, `test_sign_quiz.py`; `test_drive_junction.py`'s
  `run_turn` takes a mode.
- DESIGN.md: Data types, Run modes, Failure outcomes, Display and operator
  controls, Spoken, Configuration.
- To check on the robot: Square picks it; a left and a right turn complete
  with the Pause-zone stop; a camera fix that moves s past the pivot point
  during that stop would start the pivot with part of `TURN_TIMEOUT_S` used.

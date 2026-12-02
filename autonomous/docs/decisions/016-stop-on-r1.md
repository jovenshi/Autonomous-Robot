# 016: STOP on its own button

- **Date:** 2026-11-30
- **Status:** decided

## Decision

- PS5 **R1 sends STOP in every state.**
- PS5 **Cross sends START only**, in IDLE and SAFE_STOP; elsewhere it does
  nothing.
- The display's **space bar matches Cross**: START in IDLE and SAFE_STOP,
  nothing elsewhere.
- The display keyboard's **`s` key sends STOP**, as `s` + Enter does in the
  terminal.
- The controller map in DESIGN.md and the on-screen help show this.

## Why

Cross was `START_STOP`: START in IDLE and SAFE_STOP, STOP anywhere else.
While driving by hand in IDLE, pressing it started an autonomous run. With
STOP on its own button, a STOP is always a STOP (012: it zeroes the motors
and locks out hand driving until both triggers are released).

## Affects

- `config.PS5_BUTTONS` (`reqR1` → `STOP`, `reqCross` → START only),
  `ui/gamepad.py` (`start_or_stop`, `WAITING_STATES` in `robot_types.py`), `ui/screen._key_command`,
  on-screen help, `test_operator.py`.
- DESIGN.md: operator controls.

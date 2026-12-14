# 045: What the robot does is spoken

- **Date:** 2026-12-14
- **Status:** decided (the owner's choices on each point below)

## Decision

- **Phrases:** in `STATE_PHRASES`, keyed by the most specific of
  `TURN_LEFT` / `TURN_RIGHT`, `<state>_FROM_<last state>`, `<state>`:
  Pausing, Turning left / right, Going straight, Continuing (after the pause),
  Turn complete, Lane reacquired, Recovering to centre (`RECOVERING`, as the
  pivot back starts), Safe stop; End of the course stays.
- **SAFE_STOP reasons:** `STOP_REASON_PHRASES` in `config.py`, reason text →
  "Safe stop, ..." rendered at start-up like the others; a reason with no
  entry says "Safe stop". A test fails if a reason in
  `behavior/state_machine.py` has no entry.
- **Modes:** DRIVE only, except SAFE_STOP and FINISHED (every mode). The
  intersection quiz speaks what it did before.
- **Queue:** action phrases are never dropped and play before any waiting
  zone or sign phrase; zones and signs keep one waiting per kind.
- **Data path:** `UiPacket` gains `state_t`, `turn_direction`, `turn_phase`,
  `recovering` and `finish_phase` from `Behaviour` (the last three and
  `state_t` for step 4's CAMERA view), and the operator loop passes every
  packet to the announcer, not only the newest each display cycle.

## Why

- The final's sheets score audio (Stations 3 and 4, the owner); only signs,
  zones and FINISHED were spoken.
- TURN is one state for both directions, so the direction must reach the
  operator process; one `robot_types.py` change serves steps 3 and 4.
- The display reads packets at `UI_HZ` (10 Hz): with only the newest, a
  short state (REACQUIRE needs 5 loops, 0.17 s) and its transitions could be
  missed. Every packet is already sent, so the announcer sees them all.
- Rendering a reason when it happens would take about 0.5 s (text2wave on
  the Pi) and speak long reasons in full (3.9 s for "advance did not reach
  the junction centre"); the list renders once, about 7 s on the first start.
- Also considered: a "say this" event in the packet (decided in the main
  process); lost when the display drops a packet, and two events in one
  display cycle would need a list.

## Affects

- Code: `robot_types.UiPacket`, `ui/link.make_ui_packet`, `ui/announcer.py`,
  `ui/screen.py` (`run_ui`, `_drain`), `config.py` (`STATE_PHRASES`,
  `STOP_REASON_PHRASES`).
- Tests: `test_operator.py` (each phrase, order, never dropped, DRIVE only,
  every reason has a phrase), `test_main.py` (the packet's fields),
  `test_drive_junction.py` (Going straight and Lane reacquired in a closed
  DRIVE run).
- DESIGN.md: Display and operator controls (Spoken), Data types (UiPacket),
  the ui/ table, configuration.
- Simulated with the rendered phrases (straight, pause, right turn at 0.3):
  Going straight about 0.3 s after CROSS starts, Pausing 0.3 s after the stop,
  Continuing as it moves off, Lane reacquired up to 1.8 s late behind a zone
  phrase. To hear on the course.

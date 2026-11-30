# 009: DECIDE at the start of the PAUSE zone

- **Date:** 2026-11-30
- **Status:** decided

## Decision

DECIDE runs when the location service first reports the PAUSE zone. A PAUSE
sign → STOP_HOLD for `STOP_HOLD_S`, then DECIDE again with the pause served,
then TURN (LEFT / RIGHT) or CROSS (STRAIGHT, or the UNKNOWN fallback).

## Why

The sign is read in the READ_SIGN zone, before PAUSE. The brief says PAUSE
activates "at the pause location", which is the course's PAUSE zone.

## Affects

- `behavior/state_machine` (`_on_approach`, `_on_decide`, `_on_stop_hold`),
  `choose_action`.
- DESIGN.md: behaviour table, "Turn service" (action-location cue).

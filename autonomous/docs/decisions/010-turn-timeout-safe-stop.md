# 010: Turn timeout ends in SAFE_STOP

- **Date:** 2026-11-30
- **Status:** decided

## Decision

If the pivot hasn't finished within `TURN_TIMEOUT_S`, the robot goes to
SAFE_STOP with the reason "turn timeout".

## Why

The brief asks for correction limits and a timeout when a turn overshoots or
stops progressing, and a clear outcome. Handing over to REACQUIRE (as CROSS
does) could drive off on the wrong branch.

## Affects

- `behavior/state_machine` (TURN), `config.TURN_TIMEOUT_S`.
- DESIGN.md, "Turn service": failure table.

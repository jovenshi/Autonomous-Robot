# 017: How the pivot finishes, and what its timeout counts

- **Date:** 2026-11-30
- **Status:** decided; the settle rule also needs a low yaw rate since 026

## Decision

- The pivot is done when IMU yaw is within `TURN_TOL_DEG` of the target for
  `TURN_SETTLE_FRAMES` loops in a row. Start value 3, marked as a start value.
- `TURN_TIMEOUT_S` counts from the start of the pivot only. The advance has its
  own cap, `TURN_ADVANCE_MAX_S`, counted from TURN entry (007).

## Why

The brief asks for "an agreed tolerance and settling rule": a single sample
inside the tolerance can be an overshoot passing through. Keeping the two
timers separate means a long advance can't eat into the pivot's time, and each
SAFE_STOP reason says which phase failed.

## Affects

- `control/turn_controller.turn_done`, `behavior/state_machine` (TURN).
- Config: `TURN_SETTLE_FRAMES` (new, 3); `TURN_TIMEOUT_S` comment.
- DESIGN.md, "Turn service": Phases, Failure outcomes; turn step 2.

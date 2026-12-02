# 020: DECIDE resolves in the same step

- **Date:** 2026-11-30
- **Status:** decided

## Decision

When APPROACH hands over to DECIDE, `step` runs DECIDE's handler at once, so
the robot goes straight on to STOP_HOLD, TURN or CROSS in the same loop. There
is no loop with speed 0 between APPROACH and the action.

## Why

DECIDE is a decision, not a motion. In `_STOPPED_STATES` a one-loop DECIDE
would send speed 0 for 33 ms between two driving states, a small jerk with no
purpose.

## Affects

- `behavior/state_machine.step` / `_on_decide`; `control/command._STOPPED_STATES`.
- BUILD_STATUS row 39. DESIGN.md: turn step 1.

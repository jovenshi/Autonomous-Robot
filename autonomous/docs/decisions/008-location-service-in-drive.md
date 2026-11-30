# 008: The location service runs in DRIVE

- **Date:** 2026-11-30
- **Status:** decided

## Decision

`Behaviour` receives the `LocationObs` in DRIVE as well as in
QUIZ_INTERSECTION, so DECIDE, STOP_HOLD, TURN and CROSS run on the course in
DRIVE. QUIZ_INTERSECTION stays as it is (straight through every junction, a
judging pause at each zone change).

## Why

Today the location is used only in QUIZ_INTERSECTION, so in DRIVE a voted sign
never acts and the robot lane-follows through every junction.

## Affects

- `behavior/state_machine.Behaviour.step` (where `location` is dropped outside
  the quiz), `_quiz_target`, the DRIVE handlers.
- Judging pauses stay QUIZ_INTERSECTION only.
- DESIGN.md: run modes, behaviour table.

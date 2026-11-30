# 005: GO_STRAIGHT is carried through the junction by CROSS

- **Date:** 2026-11-30
- **Status:** decided

## Decision

A STRAIGHT action is driven by the existing CROSS state: `hold_steer` on
`road_yaw` at `CROSS_SPEED`, then REACQUIRE and lane following, as in the
intersection quiz.

## Why

CROSS is built and tested in the intersection quiz. Lane following inside the
junction could lock onto the crossing road's yellow line, which is
perpendicular to the robot.

## Affects

- DESIGN.md, "Turn service": who carries GO_STRAIGHT.
- `behavior/state_machine._on_cross`, `control/command.drive_for_state` (CROSS
  branch). No new code for the straight case beyond DECIDE choosing CROSS.

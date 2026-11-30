# 018: Where the advance ends: s ≥ TURN_PIVOT_S_M

- **Date:** 2026-11-30
- **Status:** decided (value to tune on the course)

## Decision

The advance ends at s ≥ `TURN_PIVOT_S_M` (proposed name), not at s ≥ 0. Start
value 0.0 m, marked as a start value; the course trials tune it by measuring
with a tape where the rear axle really stops before the pivot.

## Why

Against the tape, the estimate reads 2-6 cm short at the true centre (dash
odometry undercounts through the junction, 007), so ending at s ≥ 0 pivots the
robot 2-6 cm past the centre. One offset in `config.py` lets the trials correct
that without changing code.

## Affects

- `behavior/state_machine` (TURN advance); config `TURN_PIVOT_S_M` (new).
- DESIGN.md: Phases, turn step 2, evidence plan (pivot position against a tape).
- Assist (b) keeps s ≥ `TURN_PIVOT_S_M` as its fallback.

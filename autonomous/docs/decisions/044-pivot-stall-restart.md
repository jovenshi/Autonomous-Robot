# 044: A pivot stopped short of the band is started again

- **Date:** 2026-12-13
- **Status:** decided; the two values are start values, to check on the mat

## Decision

`turn_steer` takes the IMU yaw rate. Outside `TURN_TOL_DEG`, while the robot
turns slower than `TURN_STALL_DPS` (2°/s), the steer floor is
`TURN_BREAKAWAY_STEER` (0.2) instead of `TURN_MIN_STEER` (0.053). Once it
turns again the floor is `TURN_MIN_STEER`; inside the band the steer stays 0
(026). Every pivot uses it: left pivot 1 and pivot 2, and right turns.

## Why

Five left turns ended in SAFE_STOP "first pivot timeout"
(`logs/run_20261210_163932`; `run_20261213_193924`; `run_20261213_200340`
three times). Every pivot ends by friction as the P steer falls: the
successful ones stopped at +57° to +63°, inside the band; these five
stopped at +52.5° to +55.9°, with 0.053-0.060 steer left, and sat still
until `TURN_TIMEOUT_S`. They had the slowest pivots (peak 84-95°/s against
88-112°/s), and today's were slower overall: the battery was low. Decision
032 kept 0.053 because pivots "start already moving and settle within
`TURN_TOL_DEG`"; these stopped outside it. From rest on the mat
(`calibration/steer_20261209_001134`), 0.05 didn't turn either way and 0.1
kept turning one way only (23°/s); 0.2 turned both ways (50-61°/s), hence the
start value. The gyro reads within 0.2°/s at rest, and the stalled pivots
-0.6 to +0.1°/s, hence 2°/s.

Turned down:
- `TURN_MIN_STEER` raised to the mat fit's 0.077 or more: it changes every
  pivot's approach to the band (more coast-through), and 0.1 still didn't
  start the robot from rest one way.
- Accepting a stalled pivot 1 and letting the diagonal's `hold_steer`
  correct the heading: changes the turn's geometry and decision 039's sign
  margin.
- Only charging the battery: 12-10's failure was on a fuller battery, and
  good pivots stopped only 1-2° inside the band.

## Affects

- `control/turn_controller.turn_steer`, `control/command.py`, config
  (`TURN_STALL_DPS`, `TURN_BREAKAWAY_STEER`), tests, DESIGN.md (turn
  functions, turn step 3, failure table, configuration).
- `tools/lane_sim.Plant` has no static friction, so the sim never stalls;
  the restart is checked by unit tests only.
- To measure on the mat: pivot from rest at steer 0.12, 0.15 and 0.2 each
  way and take the lowest that starts reliably both ways, plus a margin; then
  left and right turns on a charged and a part-run battery, checking that a
  restarted pivot settles in the band without going past it.

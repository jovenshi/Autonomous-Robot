# 026: Gentler pivots, and settled means slowed down

- **Date:** 2026-12-05
- **Status:** decided (amends 017's settle rule); revisit after the mat runs

## Decision

- Turn pivots: `TURN_KP` 0.008 (was 0.02) and a cap, `TURN_MAX_STEER` 0.3
  (was 1.0), both directions. Outside `TURN_TOL_DEG` the steer is never below
  `TURN_MIN_STEER` (0.053, the measured pivot deadband plus a margin; every
  command reaches the wheels above `MOTOR_DEADBAND`); inside it is 0, so the
  robot slows to a stop in the band.
- A pivot is settled when it is within `TURN_TOL_DEG` **and** turning slower
  than `TURN_SETTLE_MAX_DPS` (15°/s) for `TURN_SETTLE_FRAMES` loops in a row.
- The knock-recovery pivot keeps its old gain as `RECOVER_KP` (0.02); it used
  to share `TURN_KP`.
- The pivot model (`tools/lane_sim.Plant`, speed 0) gets a lag and a rate
  limit fitted to the mat: `PIVOT_LAG_S` 0.18 s, `PIVOT_MAX_DPS` 210°/s.

## Why

The first two-stage left turn on the mat (logs/run_20261205_182123) cleared
the sign and ended +4 cm from the new line, but pivot 1 was fast and choppy:
full steer for 0.9 s, 173°/s, 13.8° overshoot, then a swing back. The three
earlier pivots overshot 3-16°.

The measured model (gain 297°/s per unit, 0.054 s dead time, 0.07 s lag)
pivoted 90° in 0.8 s at 275°/s, much faster than the mat. With the measured
gain and dead time kept, a 0.18 s lag and a 210°/s limit fit the four mat
pivots (1.67-2.13 s, 173-197°/s); it overstates the overshoot (19° against
3-16°), the cautious side. On that model, zero steer inside the band:

| Setting | Overshoot | Reversals | Pivot time | Error after it coasts |
| --- | --- | --- | --- | --- |
| KP 0.02, cap 1.0 (before) | 18-19° | 1 | 1.2 s | up to 10° |
| KP 0.012, cap 0.4 | 8-11° | 0-1 | 0.9-1.7 s | up to +10.8° |
| KP 0.008, cap 0.3 | about 4° | 0 | 1.2-1.4 s | about +4° |

Without a rate check, three loops inside ±3° can pass while the robot swings
through the band; it then coasts on (+10.8° on a 75° pivot at KP 0.012).
Turned down: yaw-rate damping in `turn_steer` (it hunted on this robot's lag,
1-8 reversals), KP 0.012 / cap 0.4 (still 8-11° over on the fitted model).

## Affects

- `control/turn_controller.py` (`turn_steer`, `turn_done`), `control/command.py`
  (recovery uses `RECOVER_KP`), `behavior/state_machine.py`, `tools/lane_sim.py`,
  `config.py`; DESIGN.md turn phases, functions and configuration.
- To measure on the mat: pivot time, overshoot and settled heading with the
  new gains, against the fitted model. Speed ramps at the diagonal's start and
  end are left for later.

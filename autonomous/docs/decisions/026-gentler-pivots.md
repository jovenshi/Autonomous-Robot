# 026: Gentler pivots, and settled means slowed down

- **Date:** 2026-12-05
- **Status:** decided (amends 017's settle rule); confirmed on the mat 2026-12-08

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
- The pivot model (`tools/lane_sim.Plant`, speed 0) gets its own gain, lag
  and rate limit, fitted to eight mat pivots (2026-12-08, below):
  `PIVOT_DPS_PER_UNIT` 400°/s per unit, `PIVOT_LAG_S` 0.12 s, `PIVOT_MAX_DPS`
  195°/s. `STEER_YAW_DPS_PER_UNIT` stays the steering test's measurement
  (297 at speed 0, from rest); `PIVOT_DPS_PER_UNIT` None falls back to it.
  First fit (2026-12-05, four old-gain pivots, the measured gain kept): lag
  0.18 s, cap 210°/s.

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

## Mat results (2026-12-08)

Four turns with these gains (two left, two right; `logs/run_20261208_155134`,
`155520`, `155658`, `160226`), against the four pivots above at the old
gains. Errors against the target: for left turns the logged target, for
right turns the approach heading (road_yaw isn't logged), so about ±1°.

| | Old gains (4 pivots) | New gains (4 pivots) |
| --- | --- | --- |
| Main pivot time | 1.63-2.10 s | 1.10-1.20 s |
| Peak rate | 173-197°/s | 111-113°/s |
| Overshoot | 5.4-13.8° | 1.7-2.6° |
| Swing-backs | 1-2 | 0 |
| Settled, past the target | -2.1 to +2.2° | +1.2 to +2.6° (always past) |
| After settling | coasted up to 4° on | held |

The left turn's last 15° pivot: 0.63 s, settled 1.7° and 2.5° short (zero
steer inside the band stops it at the band's near edge). Pivot time fell
because nothing swings back.

The fitted model (gain 297°/s per unit, lag 0.18 s, cap 210°/s) is too slow
for the new pivots: 1.40-1.57 s, 88°/s and 4.0° overshoot. Fitting gain, lag and
cap to all eight pivots (dead time 0.054 s kept) gives gain 400-420, lag
0.10-0.12 s, cap 195: 119°/s and 3.5° overshoot with the new gains, still on
the cautious side. Neither fit reproduces the old pivots' long swing-backs
(model 1.2-1.5 s against 1.6-2.1 s). A higher gain than the steering test's
297 is plausible: every mat pivot starts from the advance with the wheels
rolling; the steering test pivots from rest. The refit is applied, as its own
config value so a steering-test APPLY doesn't overwrite it.

## Affects

- `control/turn_controller.py` (`turn_steer`, `turn_done`), `control/command.py`
  (recovery uses `RECOVER_KP`), `behavior/state_machine.py`, `tools/lane_sim.py`,
  `config.py` (`PIVOT_DPS_PER_UNIT`, `PIVOT_LAG_S`, `PIVOT_MAX_DPS`); DESIGN.md turn phases, functions and configuration.
- To measure on the mat: pivot time, overshoot and settled heading with the
  new gains, against the fitted model. Speed ramps at the diagonal's start and
  end are left for later.

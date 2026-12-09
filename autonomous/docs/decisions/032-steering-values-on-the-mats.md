# 032: Steering values from the mats; deadband and pivot minimum kept

- **Date:** 2026-12-09
- **Status:** decided

## Decision

The steering test runs on the course mats at speed 0.3 only (`STEER_TEST_SPEEDS`).
From the 2026-12-09 mat run (`calibration/steer_20261209_001134`) config takes the
gain table `{0.0: 327.94, 0.3: 375.1}`, trim `{0.3: 0.0022}`, dead time 0.055 s,
lag 0.08 s and 0.982 m/s per unit. `STEER_DEADBAND` stays 0.063 and
`TURN_MIN_STEER` 0.053 (both from the 2026-11-15 floor test), not the run's 0.092
and 0.077.

## Why

The robot skid-steers, so the surface sets its turn response: the floor run of
2026-12-08 gave a pivot gain of 368, the mats 328. On the mats the turn rate rises
along a curve rather than a line: at speed 0.3, 2.7 / 9 / 29 / 84 deg/s at steer
0.05 / 0.1 / 0.2 / 0.3. The tool's line fit puts the deadband at 0.092, which
would turn a correction meant for about 4 deg/s into about 9 deg/s; lane following
on the mats has run well with 0.063. The pivot fit's 0.027 (so 0.077) doesn't fit
either: from rest, steer 0.1 to the right didn't turn at all and to the left gave
24 deg/s, while real pivots start already moving and settle within
`TURN_TOL_DEG` with 0.053. Turned down: pressing APPLY (writes all values,
deadband included); keeping the floor values (wrong surface).

## Affects

DESIGN.md steering response test and config tables; `config.py` steering
section. Checked on the course 2026-12-09 (`logs/run_20261209_001914`, pause
junction then right turn; `run_20261209_002340`, stopped after the cross): before
the first junction the robot sat +7 mm right of the line (RMS 7.5-7.7 mm, peak
11 mm), as with the old values (+3 to +7 mm); after the cross +16 to +17 mm
(peak 35 mm), the same as the old values on 2026-12-05 (`run_20261205_181949`),
so that offset comes from the cross. The pivot overshot about 2.4 deg and landed
1.4 cm before the junction centre, as before. A deadband model shaped like the
mat curve is open (BUILD_STATUS row 46).

# 025: Left turns in two stages, clear of the sign

- **Date:** 2026-12-05
- **Status:** decided (amends 007: where the turn pivots); mat-checked 2026-12-05 and 2026-12-08; pivot 1's point, angle and the diagonal amended by 039

## Decision

- **Left turns:** pivot to 75° about 18 cm before the junction centre (rear
  axle), drive straight about 70 cm along that heading until the axle is on
  the new road's centre line, then pivot the last 15° to 90°. The robot
  overhangs the near-left corner's grass by about 10 cm and stays 4.5 cm from
  the sign, nominally.
- **Right turns:** the in-place pivot at the centre (007, 018) stays. Its
  swing overhangs the far-right corner by about 17 cm, where there is no sign.
- Left and right turns may differ. The pivot point is the rear axle, which
  is about 3 cm from the robot's back edge.

## Why

At the centre, the left pivot knocked the sign down on two of two turns (and
on a third when the pivot was 8 cm long). Measured: the sign's nearest edge is
25 cm beyond and 25 cm left of the centre (35 cm away, 8.5 cm out on the
grass); the robot's front-left corner is 43 cm ahead of and 14 cm left of the
rear axle (45 cm away). From a model of the junction (the 30.5 cm road,
`ROAD_WIDTH_M`, with corners rounded from `JUNCTION_CORNER_M`), the robot as
a 3 + 43 cm by 28 cm rectangle, and the first pivot's overshoot of up to 10°:

| Turn shape | Most off the road | Sign |
| --- | --- | --- |
| Pivot at the centre | 16.7 cm (far-left corner) | 8.1 cm overlap |
| Pivot 16.5 cm early (A) or 16.2 cm right of the line (B) | B: the robot's right half off the road before the turn | 3 cm clear |
| Any single arc, forward or reversing | 13.8 cm or more | overlap |
| Two-stage, left as above | 9.8 cm (near-left corner) | 4.5 cm clear |

Turned down:
- A and B: 16 cm of shift; A ends 16.5 cm off the new road's line; B
  puts the robot off the road on the right before the turn.
- An arc: worse than the pivot at every radius.
- A fully on-road turn: none exists for this robot (28 cm wide on a 30.5 cm
  road) except long back-and-forth shuffles that need centimetre position
  control, which the robot doesn't have (no wheel encoders).

### Robustness

- Worst case of the model: with the pivot start ±3 cm, the heading held over
  the diagonal ±3° (`TURN_TOL_DEG`) and the diagonal ±10% long, the left turn
  can overhang up to 20 cm, come within 1.9 cm of the sign, and end up to
  8.8 cm off the new line, beyond the 5 cm lateral offset lane following has
  been checked against. The heading error over the 70 cm diagonal is the
  largest part; a settle error alone is partly corrected by `hold_steer`
  along the diagonal.
- Closed-loop sim (`test_drive_junction.run_turn`, the measured robot model
  of `tools/lane_sim.Plant`), no errors, pivot 1 at the design point: 4.0 cm
  from the sign, ends 1.6 cm past the new line. Pivot 1 starting 2 cm late
  (true −0.16) cuts the gap to 2.3 cm, so its start matters most for the sign.
- Pivot 1's settle: at the old gains the yaw was still moving 1-2.5° per
  loop when it settled, after overshoots of 4-12°. With decision 026's gains
  it settles still, 1.2° and 1.9° past 75° on the mat, so the heading error
  over the diagonal is now about 2°, inside the ±3° worst case above. A ±1.5°
  settle is in reach but wasn't needed on these runs.
- On the mat (left arm 137 cm; tape, since REACQUIRE can't see the line
  after a left turn there):

  | Run | Gains | Pivot 1 settled | Diagonal | Sign | End offset |
  | --- | --- | --- | --- | --- | --- |
  | `run_20261205_182123` | old | -2.1° | 2.39 s, learned 0.977 | clear | +4 cm |
  | `run_20261208_155134` | 026 | +1.2° | 2.53 s, learned 0.924 | clear | 2 cm short (start side) |
  | `run_20261208_155520` | 026 | +1.9° | 2.47 s, learned 0.945 | clear | 3 cm short (start side) |

  All inside the 5 cm lane-following check. Right turns (`155658`,
  `160226`): REACQUIRE read -1.1 and -0.6 cm (left of the line), tape about
  2 cm left on both.
- Optional, later: a Monte Carlo through the closed-loop sim (start ±3 cm,
  heading ±3° and ±1.5°, diagonal ±10%, independent draws) for the share of
  turns that break the 3 cm sign margin and the 5 cm end offset.
  `run_turn` takes the error inputs for it. Not run: the mat runs come first.

## Affects

- Turn service, phases (DESIGN.md): left turns get a first pivot, a diagonal
  drive and a second pivot; `TURN_PIVOT_S_M` stays the right turn's pivot
  point. New config values (names agreed when built) for the first pivot's
  angle and s, and the diagonal's length.
- `behavior/state_machine.py` (`_on_turn`), `control/command.py` (`_turn_drive`),
  tests.
- To measure on the mat: the diagonal's real length at `APPROACH_SPEED` (no
  dash odometry across the junction), the overhang and the sign gap, and
  where the turn ends against the new line.
- Possible later: end the diagonal on the front camera's view of the new
  road's line (turn step 5) instead of distance, which removes most of the
  end error.

# 041: Stop on the black end mat

- **Date:** 2026-12-13
- **Status:** decided

## Decision

The course ends on a plain black mat. When the front camera's lane rows show
no grass, no yellow and little brightness for `END_FRONT_FRAMES` frames in a
row, in LANE_FOLLOW, APPROACH, CROSS or REACQUIRE, the robot enters a new
state, FINISHED. It holds `road_yaw` at `APPROACH_SPEED` until the side
camera's band reads the mat for `END_SIDE_FRAMES` frames, then stops
("End of the course", shown and spoken). START or STOP → IDLE. If it isn't on
the mat within `END_ONTO_MAT_MAX_S`: SAFE_STOP "end mat not reached".
The cue's rows, the extra 10 cm and the limit changed in decision 043.

## Why

- The demo-room recordings of 2026-12-10 (`demo_room_end_condition_*`, and
  `demo_room_left_right_cross_165519`) show the problem. On the one-tone mat
  the road cut splits the mat, the lane follows false edges and the mat's seam
  starts a false junction pass. One run ended in "wrong branch", the other was
  stopped by hand.
- The cue uses what the mat lacks, not the road mask. Grass and yellow are
  absent only on the mat; the brightness test rules out the carpet, the test
  room's floor and sun glare, the only other views without them.
- The owner chose to stop **on** the mat, not where the front camera first
  sees it (about 0.6 m short), and not after a set distance (no dashes to
  count there). The side camera says when the robot itself is on it.
- The owner chose a new FINISHED state over SAFE_STOP "end of course" (a
  finish would look like a fault) or IDLE (nothing says why it stopped).
- Not in TURN: a left turn near the mat's edge faced the carpet in
  `demo_room_20261210_161518`, and both cues fired.

## Affects

DESIGN.md: End of the course, the state table, Motor authority, the
configuration tables. Code: `perception/color.py` (`mask_grass`,
`end_mat_view`), `FrontResult.end_mat`, `behavior/state_machine.py`
(FINISHED), `control/command.py`, the announcer and the panel colour.

The end mat is about 1.5 m long (the user, 2026-12-13). The robot's front
leaves it with the rear axle 1.17 m past the near edge, and
`END_ONTO_MAT_MAX_S` = 4.0 s is at most 1.15 m at 0.3. Still to measure: a run
onto the mat on the robot, and the cue in sunny light.

# 061: The side camera's mat reading counts only after grass

- **Date:** 2026-12-15
- **Status:** decided

## Decision

In FINISHED the side camera's `END_SIDE_FRAMES` mat frames (decision 041) are
counted only once the band has read grass (`road_frac` ≤
`SIDE_GRASS_MAX_FRAC`) since the front cue. Then `END_EXTRA_M` (0.10 m) on,
as before.

## Why

- The owner saw the robot stop short of the end mat after a right turn. In
  `run_20261215_154012` the cue fired 0.2 s into REACQUIRE after the last
  right turn, with the junction's cross road still in the side band. That road
  reads as road like the mat, so the count was met at once and the robot
  stopped 0.10 m on, in the junction's EXITING zone (s +0.14), with grass
  beside it and the mat still ahead.
- Between the last junction and the mat the band sees grass. On every run that
  reached the mat (2026-12-15: 012242, 125451, 135020) the band read GRASS at
  the cue, so for them nothing changes.
- Turned down: starting the count only after the junction pass ends (more
  code, and it needs the location tracker), and a higher road fraction for the
  mat (the cross road reads as fully road as the mat does).
- If the band never reads grass the robot drives on to `END_ONTO_MAT_MAX_S`
  (7.0 s, at most 2.02 m) and stops with "end mat not reached".

## Affects

- Code: `behavior/state_machine.py` (`_on_end_mat`, `_start_finish`),
  `config.py` (the `END_SIDE_FRAMES` comment).
- Tests: `test_end_of_course.py::test_road_beside_the_robot_at_the_cue_is_not_the_mat`.
- DESIGN.md: End of the course, the state table.
- To check on the robot: a right turn at the last junction, then onto the
  mat, stopping with the robot's front about 0.5-0.6 m onto it.

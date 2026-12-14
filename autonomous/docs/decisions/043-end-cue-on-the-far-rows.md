# 043: The end cue looks at the far rows; 10 cm more onto the mat

- **Date:** 2026-12-13
- **Status:** decided

## Decision

The end-mat cue (decision 041) looks only at the two farthest front bands
(`END_FAR_BANDS` = 2, 1.10-1.29 m ahead), not all the lane rows. After the side
camera reads the mat, FINISHED drives on `END_EXTRA_M` = 0.10 m (timed) before
stopping. `END_ONTO_MAT_MAX_S` goes from 4.0 to 7.0 s for the longer drive.

## Why

- On the robot (runs 201033 and 231857, 2026-12-13) the robot followed a false
  lane for 1.5-2 s before FINISHED, rocking (conf 0-0.29): the mat had reached
  the nearer rows, but the cue waited for it to fill all of them.
- Surveyed over every front recording (63, sign sets left out): the far two
  bands fire about 1.3 s sooner on the six that reach the mat, and no other
  recording has 2 such frames in a row. The farthest band alone fires 1.8 s
  sooner but gives 6 in a row on `quiz_intersection_20261115_223531`. Three
  bands: 0.9 s sooner.
- The user asked for the robot to stop about 10 cm further onto the mat. The
  mat has no dashes to count, so the distance is timed, as the left turn's
  diagonal is.

## Affects

DESIGN.md: End of the course, the state table, the configuration table. Code:
`perception/color.py` (`end_mat_view`), `behavior/state_machine.py`
(FINISHED, `_approach_time_s`), `config.py`. Still to measure: a run onto the
mat on the robot (where it stops, the time from the cue to the side camera's
reading).

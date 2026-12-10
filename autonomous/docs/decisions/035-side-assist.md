# 035: Assist (b): the advance ends on the side camera's line

- **Date:** 2026-12-09
- **Status:** decided (turn step 8; on, after the course trials of 2026-12-09); "right turns only" revised by 039: the left turn's pivot 1 is on the line too

## Decision

With `TURN_SIDE_ASSIST_ENABLED` (on), a right turn's advance ends on the
side camera's view of the cross road's line (`SideResult.axle_line_x_m`,
decision 034) instead of on s.

**Which turns:**
- Right turns pivot when the line reads `SIDE_AXLE_LINE_TOL_M` or less.
- Left turns don't use it: pivot 1 stays on `TURN_LEFT_PIVOT1_S_M`.

**Trigger:**
- It takes `SIDE_AXLE_LINE_FRAMES` (2) new, fresh side frames in a row at or
  past the point.
- A repeated frame doesn't count.
- A reading further than `SIDE_FIX_GATE_M` (0.10 m, reused) from where s puts
  the line (−s) is ignored.

**Fallback:**
- If no line was read during this advance (no side camera, or no road on the
  right), s ends it as before.
- If a line was read and then lost, s past the usual point by
  `SIDE_ASSIST_S_LATE_M` (0.06 m) ends it.
- `TURN_ADVANCE_MAX_S` still caps the advance.

**Lead:** `SIDE_AXLE_LINE_TOL_M` = 0.09 m, MEASURED against a tape (see
Course trials).

**Logging:** the trigger is printed, for example "TURN: pivot at s −0.07
(line +0.4 cm)". The loop log gets an `axle_line_x_m` column.

## Why

- **Line first, s backstop:** if whichever came first decided, an early s
  would pre-empt the line, and the trials couldn't show what the assist
  adds. The late backstop stops a lost line from running the advance long.
  The margin is the estimate's 2-6 cm undercount.
- **Gate and 2 frames:**
  - On the recordings, single stray readings appeared away from the line's
    path.
  - Two frames at 19 fps is about 1.5 cm of travel at `APPROACH_SPEED`, which
    the lead can absorb.
  - Also considered: s only (one stray frame fires it) and frames only (no
    check against the odometry).
- **Right turns only:** in every trial advance the side camera first read
  the line at +24 to +25 cm, at s −0.22 to −0.24. The left turn's s point
  (−0.26) comes before that, so the left assist never saw a line and s
  decided (`run_20261209_224811`). With the lead, its point (+18 + 9 cm)
  would also be past the first reading. Also considered: letting the left
  advance wait for the line past s (it would fire on the first readings with
  no margin, and run long where no road is on the right), or leaving the
  inert left branch in the code.
- **Lead 0.09 m:** the mean overshoot of three taped right turns (about
  8.7 cm), rounded. 0.08 was the value run (1-2 cm past); 0.09 was chosen to
  centre the stop on the line.
- **On by default:** right turns stop 0-2 cm past the line however much s is
  off. s's own error varies run to run (2-6 cm short in the baseline, within
  0.5 cm in runs 224101 / 224411), and s stays the fallback.

## Course trials (2026-12-09, right turns, tape on the rear axle)

| Run | Lead | Trigger reading | Tape (+ before the line) | Overshoot past the lead point |
| --- | --- | --- | --- | --- |
| `run_20261209_224101` | 0.0 | −2.0 cm | −8.0 cm | 8.0 cm |
| `run_20261209_224411` | 0.0 | −2.4 cm | −8.5 cm | 8.5 cm |
| `run_20261209_225314` | 0.08 | +4.9 cm | −1 to −2 cm | about 9.5 cm |

- Every trigger was "line". The robot travels about 6 cm after the trigger
  frame (camera lag and the stop). The second frame lands up to about 2 cm
  past the point at 19 fps.
- The last reading before the yaw moved was 3.6-3.8 cm short of the tape
  (camera lag).
- The line read 1.5-7 cm from −s, inside the 10 cm gate; no "s, no line"
  on a right turn.
- Earlier runs, not taped: `run_20261209_181751` (pivot started by s through
  a backstop bug, since fixed; weak battery) and `223526` (line; a bad colour
  lock slowed lane following, BUILD_STATUS row 47).

## Affects

- **Code:** `behavior/state_machine.py` (`_turn_advance`, `_advance_end`,
  `_line_reached`). `main.py` now hands the side result to the behaviour
  (before this it passed None). `loop_log.py` has the new column.
- **Config:** `config.py`, the assist (b) block (`TURN_LEFT_PIVOT1_LINE_M` removed).
- **Tests:** in `test_drive_junction.py` and `test_side.py` (the fixture pins the lead to 0; one test covers the lead).
- **DESIGN.md:** turn phases (advance), staged design, evidence plan, plan
  step 8, configuration.
- **To watch:** if s ever reads 10 cm or more off at the junction, the gate
  rejects good readings and s decides; the print says "s, no line". In the
  trials −s and the line differed by 1.5-7 cm.

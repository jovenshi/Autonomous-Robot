# 035: Assist (b): the advance ends on the side camera's line

- **Date:** 2026-12-09
- **Status:** decided (turn step 8; off by default)

## Decision

With `TURN_SIDE_ASSIST_ENABLED`, the turn's advance ends on the side
camera's view of the cross road's line (`SideResult.axle_line_x_m`, decision
034) instead of on s.

**Which turns:**
- Right turns pivot when the line reads `SIDE_AXLE_LINE_TOL_M` or less.
- The left turn's pivot 1 starts at `TURN_LEFT_PIVOT1_LINE_M` (0.18 m, the
  true point of decision 025) plus that lead.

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

**Lead:** `SIDE_AXLE_LINE_TOL_M` starts at 0.0. It is a start value, to be
tuned on the course against a tape.

**Logging:** the trigger is printed, for example "TURN: pivot at s −0.07
(line +0.4 cm)". The loop log gets an `axle_line_x_m` column.

## Why

- **Both turns:** the left pivot's start matters most for the sign gap
  (decision 025), and its line is at +18 cm, inside the view (+30 to −6 cm).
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
- **Lead at 0:** no value is measured yet. The trials set it from the tape,
  the same way `TURN_PIVOT_S_M` was set.

## Affects

- **Code:** `behavior/state_machine.py` (`_turn_advance`, `_advance_end`,
  `_line_reached`). `main.py` now hands the side result to the behaviour
  (before this it passed None). `loop_log.py` has the new column.
- **Config:** `config.py`, the assist (b) block.
- **Tests:** in `test_drive_junction.py` and `test_side.py`.
- **DESIGN.md:** turn phases (advance), staged design, evidence plan, plan
  step 8, configuration.
- **To measure on the course:** where the rear axle stops, flag off and on,
  left and right, against the baseline's 2-6 cm.
- **To watch in the trials:** where s reads 8 cm short (decision 018), −s and
  the line differ by about 8 cm, inside the 10 cm gate. If the trials show
  the estimate reading 10 cm or more short, the gate rejects good readings
  and s decides; the print says "s, no line".

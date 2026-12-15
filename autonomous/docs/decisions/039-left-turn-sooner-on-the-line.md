# 039: The left turn pivots later and steeper, to be on the new line sooner

- **Date:** 2026-12-09
- **Status:** decided (amends 025's pivot 1 point, angle and diagonal); pivot 1's aim amended by 040

## Decision

- Pivot 1 at `TURN_LEFT_PIVOT1_S_M` = −0.21 (5 cm later than −0.26), aiming
  for the rear axle 20 cm before the new road's line.
- Pivot 1 to `TURN_LEFT_PIVOT1_DEG` = 60° (was 75°); pivot 2 turns the last
  30°.
- The diagonal, `TURN_LEFT_DIAGONAL_M`, is the axle's distance to the new
  road's line at pivot 1 over sin 30°: 0.40 m for the 20 cm.
- With assist (b) on, pivot 1 starts on the side camera's line: 2 new frames
  in a row at or below `TURN_LEFT_PIVOT1_LINE_M` (0.20 m) +
  `SIDE_LEFT_LINE_LEAD_M` (0.04 m, MEASURED), gated on s as for right
  turns; s at −0.21 stays the fallback. This revises decision 035's "right
  turns only".

## Why

- **The user's mat observations:** the turn finishes about 83 cm down the
  left arm, and pivot 1 could start at least 3-5 cm later without touching
  the sign. The user chose 3 cm first.
- **The tape trial** (`run_20261209_235939`, pivot 1 at −0.23, R1 after it):
  the axle was 22 cm from the line, with lots of room to the sign. The side
  camera agreed (+25.8 cm at the trigger, +23.1 cm as the yaw moved, less
  its 3.7 cm lag). The user then asked for 20 cm (5 cm later than −0.26):
  −0.21, and a 0.40 m diagonal.
- **s near pivot 1 is noisy:** in that trial a fix moved s from −0.256 to
  −0.227 in one frame, which fired the pivot; the next frames read −0.25.
  Expect a few cm of spread.
- **The full turn at −0.21** (`run_20261210_000634`, t 5836): pivot 2 ended
  with the axle about 5 cm past the new line, about 32 cm down the arm (sim:
  2.7 cm past, 36 cm). The side ENTRY edge fix (+3.1 / +3.3 cm on s) had
  come before pivot 1 in the tape trial and in this log's first turn, but
  not in this one: s read about 3 cm short, and the side camera read the
  line at +20.4 cm at the trigger (about 16.6 cm true, with the tape
  trial's 3.8 cm), so pivot 1 was about 3.5 cm late.
- **Pivot 1 on the side line (the user's choice):** the side camera's
  reading tracked the axle in every run, with or without that fix, and with
  pivot 1 at about 20 cm the line is in view from about +27 cm (decision 035
  left the left turn out because at −0.26 it wasn't). The left lead is its
  own value: the tape trial's trigger was a single s frame (3.8 cm from
  reading to tape), while the right turn's 0.09 m covers a 2-frame trigger.
  Also considered: keeping s with the diagonal sized for the average start
  (ends about ±1.5 cm), or first finding why the fix was missing.
- **The closed-loop sim** (`test_drive_junction.run_turn`, the robot as a
  3 + 43 cm by 28 cm outline, the sign's nearest edge 25 cm beyond and 25 cm
  left of the centre, s 5.5 cm short):

  | Pivot 1 | Angle | Diagonal | Sign gap | Far-side overhang | Near-side overhang | On the new line | Turn ends |
  | --- | --- | --- | --- | --- | --- | --- | --- |
  | −0.26 | 75° | 0.70 m | 5.2 cm | 10.4 cm | 13.2 cm | 61 cm down the arm | 70 cm |
  | −0.23 | 60° | 0.35 m | 2.8 cm | 21.5 cm | 6.6 cm | 22 cm | 31 cm |
  | −0.21 | 60° | 0.31 m | 1.0 cm | 21.5 cm | 4.6 cm | 19 cm | 28 cm |

  The sign gap is set by where pivot 1 starts (the closest pass is early in
  it), not by its angle: 4 and 5 cm later left 1.8 and 1.0 cm.
- **60° (the user's choice):** less swing in pivot 1 and on the line about
  40 cm sooner. The cost is the front over the far-side grass by about 21 cm
  (body over grass, not a collision). 65° gave 26 cm and 18 cm; 75° kept
  only the later start.
- **The diagonal from a tape:** its length must match the axle's true
  distance before the line at pivot 1, which depends on how short s reads
  (about 0-5.5 cm across the recent runs; decision 025 assumed 8). That
  error becomes end offset centimetre for centimetre, whatever the angle.
- **Sign margin:** the sim gives 1.0 cm at −0.21, below decision 025's 3 cm,
  but the sim assumes s 5.5 cm short; the tape trial showed lots of room at
  −0.23. The mat is the check; watch the sign in the trials.

## Affects

- **Config:** `TURN_LEFT_PIVOT1_S_M`, `TURN_LEFT_PIVOT1_DEG`,
  `TURN_LEFT_DIAGONAL_M`, `TURN_LEFT_PIVOT1_LINE_M`, `SIDE_LEFT_LINE_LEAD_M`,
  the `TURN_DIAGONAL_MAX_S` comment.
- **Code:** `behavior/state_machine.py` (`_advance_end`, `_line_reached`).
- **DESIGN.md:** Turn service (left turn, advance, pivot 1 and the diagonal),
  configuration.
- **Tests:** `test_drive_junction.py`: the left pivot 1 on the side line, and on s without one. The closed-loop left turn now runs with s
  1 cm short at pivot 1 (`LEFT_PIVOT1_SHORT_M`, from the tape) instead of the
  right turn's 8 cm; it ends 2.7 cm past the new line, 36 cm down the arm.
- **The side-trigger tape** (`run_20261210_001750`, R1 after pivot 1): the
  line read +23.0 then +21.6 cm, pivot 1 fired at s −0.220 on the line, and
  the axle was 19-20 cm from the line (aim 20): about 4.5 cm past the 24 cm
  point, so the 0.04 m lead stays, MEASURED.
- **Full left turn** (`run_20261210_001917`): pivot 1 on the line (+23.6,
  then +22.3 cm); the sign cleared; after pivot 2 the axle was centred on
  the new line, about 32 cm down the arm (before: about 83 cm).

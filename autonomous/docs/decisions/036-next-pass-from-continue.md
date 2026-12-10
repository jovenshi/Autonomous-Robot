# 036: The next junction's pass starts from CONTINUE

- **Date:** 2026-12-09
- **Status:** decided

## Decision

A pass also ends on the first camera fix (crossing line or flare) in the
CONTINUE zone after the junction (s ≥ +0.35). The next pass then starts by
the usual rule (`LOCATION_START_FRAMES` fixes in a row). `LOCATION_PASS_END_M`
(+1.0 m) stays as the end when no junction follows. The frame that ends the
pass reports no pass, so the behaviour clears its held sign and its "decided"
flag as at any pass end.

## Why

- **Missed signs on back-to-back junctions:** in `run_20261209_002853` (practice
  mat, junctions about 1.75 m apart) both junctions taken right after a turn
  started their pass at s −0.75 / −0.73. The old pass ran on to +1.0 m and
  ignored the next crossing line meanwhile (a fix that far behind s is
  rejected, `LOCATION_BACK_MAX_M`). DRIVE reads signs from the pass's start
  (decision 024), and by −0.75 the sign had left the view: no sign, straight
  on. Passes from a straight start at −1.26 to −1.34 and read their sign.
- **Demo course:** the shortest spacing is about 1.83 m (user). The next
  crossing line comes into view at +0.54, in CONTINUE: its pass starts at
  about −1.28.
- **Any fix in CONTINUE is the next junction:** the camera sees 0.66-1.29 m
  ahead, so from +0.35 it sees past +1.0 of this junction. A stray fix only
  ends the old pass early; nothing uses s there (CROSS has ended, REACQUIRE
  hands off on the lane), and a new pass still needs 3 fixes in a row.
- **Also considered:** `LOCATION_PASS_END_M` 1.0 → 0.45 (config only; works
  from 1.75 m, and depends on picking the number), and reading signs before
  any pass exists (earliest, but the held sign would have to be matched to a
  junction).
- The other missed signs in the logs were blue colour locks with a late flare
  (BUILD_STATUS rows 43, 47); this doesn't change those.

## Affects

- **Code:** `estimation/location.py` (`_on_frame`, `_past_junction`).
- **Tests:** `test_location.py` (1.83 m spacing ends the pass in CONTINUE and
  starts the next at about −1.28; at 1.55 m the fix in EXITING is ignored).
- **DESIGN.md:** Location service, Pass.
- **Course check** (`run_20261209_231454`, a full circle of right turns,
  practice mat): all four passes started at −1.30 to −1.34 and read RIGHT;
  passes 1 and 3 ended in CONTINUE at +0.47 / +0.38 and the next pass
  started 0.10 s later at −1.34; the other gap was a normal end at +1.0.

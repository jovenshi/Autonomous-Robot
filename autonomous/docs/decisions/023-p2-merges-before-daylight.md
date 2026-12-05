# 023: P2 merges before the daylight recordings

- **Date:** 2026-12-05
- **Status:** decided

## Decision

- Plan step P2 (adaptive road cut) merges with the clamp at
  `ROAD_V_T_MIN` 60 / `ROAD_V_T_MAX` 170, marked "recheck on the daylight
  recordings" in `config.py` and BUILD_STATUS. It no longer waits for
  daylight recordings (021, 022).
- The daylight check is a follow-up PR, plan step P2c: run
  `python -m tools.compare_cuts` and `python -m tools.tune_colors --survey`
  on daylight recordings. If the front's Otsu goes above 170 and the lane is
  lost, widen the clamp, or split it per camera in P4 (022).

## Why

The adaptive cut matches or beats the fixed 146 on every recording so far:
the test-room runs (washed out: lane found 96% against 61%) and the four
room-light runs of 2026-12-01 (`run_20261201_210216`, `210251`, `211550`,
`211613`), where lane found is the same, crossing and flare counts match
146 within 1 frame and lane conf p10 / p50 within 0.01. No cut gives a false
cue on the 8 `test/data/seam/` frames. No daylight recording could be made (cloudy), and the
fixed 146 it replaces is no better placed for daylight. Holding P2 would
hold P3 and the turn steps behind it.

## Affects

- DESIGN.md turn implementation plan: P2's "done when" and a new P2c row.
- `tools/compare_cuts.py` (new): fixed 146, raw Otsu and the clamp compared
  per recording, and false cues on `test/data/seam/`.
- Still to measure: the daylight recordings (P2c).

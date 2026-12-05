# 014: Road brightness cut goes back to adaptive

- **Date:** 2026-11-30
- **Status:** decided

## Decision

- The road mask returns to the designed per-frame threshold: Otsu on the
  region's V channel, clamped between `ROAD_V_T_MIN` and `ROAD_V_T_MAX` with a
  real gap between them.
- It is a plan step of its own. The new values are tested on the test-room
  recordings (run_20261116_145642, run_20261116_145722, run_20261116_154123)
  and the 8 `test/data/seam/` frames (4 from November, 4 from `straight_4`) before the fixed cut of 146 is removed.
- Until then the fixed cut stays and is logged in BUILD_STATUS as a
  nonconformity.

## Why

`ROAD_V_T_MIN = ROAD_V_T_MAX = 146` came from `tools/tune_colors.py`, which
sets both to the midpoint when the road and not-road taps overlap in
brightness (most likely an APPLY of the road step on 2026-11-16). A fixed cut
can't follow changes in light. It also makes the side camera read grass as
road (3 `test_side.py` failures). Nothing recorded why 146 was chosen.

## Affects

- `config.py` (`ROAD_V_T_MIN`, `ROAD_V_T_MAX`), `perception/color.road_v_cut`.
- `tools/tune_colors.py` should not silently close the clamp when taps overlap.
  The step decides how: warn and keep a gap, or ask for more taps.
- BUILD_STATUS row 2; DESIGN.md implementation plan.

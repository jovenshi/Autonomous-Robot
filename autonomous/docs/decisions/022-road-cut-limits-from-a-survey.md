# 022: Road cut limits come from a survey of recordings

- **Date:** 2026-12-01
- **Status:** decided; amended by 028 (`ROAD_S_MAX` split per camera; the clamp checked in daylight) and 031 (the side camera has its own cut; the clamp is the front camera's)

## Decision

- One clamp for both cameras for now: `ROAD_V_T_MIN` = 60, `ROAD_V_T_MAX` =
  170, from the Otsu survey of the test-room recordings (raw Otsu 64-192).
  The top is held at 170 by the side camera's test frames, which are
  synthetic (grass V 175). Rechecked on the room-light and daylight
  recordings before P2 merges; if daylight takes the front's Otsu above 170,
  the clamp splits per camera in P4. Changed by 023: P2 merges before the
  daylight recordings; their check is a follow-up, P2c.
- P4 decides whether the side camera uses an adaptive cut at all: on a
  straight it usually has no road in view, so Otsu may call grass road and
  fake an ENTRY edge.
- `tools/tune_colors.py` no longer sets the limits from taps. Taps set the
  colour tests (`ROAD_S_MAX`); road and NOT ROAD taps too close in brightness
  are reported (screen and terminal) and nothing is written for them. The
  limits come from `python -m tools.tune_colors --survey`, which prints and
  writes nothing.
- The old-mount side test frames pass with the adaptive cut: their xfail
  marks are removed; P4 replaces the frames.

## Why

The raw cut runs from 64 (test lighting) to 192 (washed out) across three
recordings of one day, so limits set from one frame's taps can't hold; the
fixed 146 lost the lane on 39% of the washed-out run's frames (96% found with
60-170). A clamp above 170 lets an all-grass side view read as road; a
separate side clamp was turned down until the daylight recordings show it is
needed.

## Affects

- `config.py` (`ROAD_V_T_MIN`, `ROAD_V_T_MAX`), `tools/tune_colors.py`,
  `test_side.py`, `test_tools.py`.
- DESIGN.md: lighting, configuration table, tools table, plan step P4.
- Room light, 2026-12-01 (`run_20261201_210216`, `run_20261201_210251`):
  front raw Otsu 125-171, the top clips 2% of frames, lane found 100%;
  lane, crossing and flare results match the fixed 146 within 1 frame. New
  side mount: grass about S 86, V 169, just under `ROAD_S_MAX` 90 and the
  top of 170 (for P4).
- Still to measure: the survey on daylight recordings. The test-room
  recordings the limits were first set from were deleted on 2026-12-01;
  their numbers are above, their key frames in `test/data/seam/` and
  `test/data/compat/`.

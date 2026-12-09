# 021: The course has daylight from windows

- **Date:** 2026-11-30
- **Status:** decided; P2b amended by 027 (the colour lock, not the exposure mode)

## Decision

- The lighting is room lights plus daylight from windows, which can change
  during a run.
- Plan step P2 (adaptive road threshold, 014) is tested on recordings made in
  daylight as well as in room light. Changed by 023: P2 merges on the
  room-light evidence and the daylight check is a follow-up, P2c.
- A new plan item, P2b, compares `EXPOSURE_MODE` 'locked' and 'managed' under
  changing daylight, and the better one goes in `config.py`.

## Why

Exposure locked at start-up and a fixed road threshold both assume the light
stays as it was. Daylight moves with clouds and the time of day, and sunlit
patches on the mat are brighter than the rest.

## Affects

- `config.EXPOSURE_MODE`, `ROAD_V_T_MIN` / `ROAD_V_T_MAX`; `hal/exposure.py`
  (managed mode runs only in `main.py`, in LANE_FOLLOW).
- DESIGN.md: Sensor errors (lighting), plan P2 and P2b, order of testing,
  evidence plan (trials in both lights).

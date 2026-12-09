# 027: P2b is about the colour lock; a manual colour check in new lighting

- **Date:** 2026-12-08
- **Status:** decided (amends 021: what P2b compares); threshold amended by 028 (`ROAD_S_MAX` 110, check limit 0.3)

## Decision

- P2b's question is the colour lock (white balance), not 'locked' against
  'managed' exposure. `EXPOSURE_MODE` stays 'locked'.
- Each exposure lock is logged: auto-exposure's exposure and gain before the
  cap, the values set, the brightness, colour gains, colour temperature, lux
  and digital gain. They are printed at start-up, written to the loop log's
  first line (`lock_<key>=<value>`) and saved in each front recording's
  `meta.json` (`exposure_lock`).
- A manual colour check, run in new lighting with the robot on the road:
  `python -m tools.tune_colors --check` (live, or on recordings), or COLOUR
  CHECK in the tools menu. Over `COLOUR_CHECK_FRAMES` (30) frames it measures
  the share of the lane region's dark, non-green pixels that `ROAD_S_MAX` turns
  away as too colourful. It fails above `COLOUR_CHECK_REJECT_MAX` (0.85, start
  value). It also prints the road's saturation, lane conf and the lock.
- Nothing checks the colour automatically while the robot runs.

## Why

On 2026-12-08 two runs (`run_20261208_155850`, `155916`) drove straight past
a RIGHT sign. Their recordings show:

- **Not the exposure cap:** the gain was 2.89, below the earlier runs'
  3.89-4.25 and far from the 8.0 ceiling.
- **Not brightness:** brightening the frames, the same factor on every
  channel, leaves lane conf exactly as it was (median 0.56). Correcting the
  colour balance to match an earlier run raises it to 0.95-0.96. The frames
  were bluer (red/green 0.73-0.76, against 0.81-0.90 in runs that worked).
  Managed exposure only changes exposure and gain, so it wouldn't have helped.
- **The mechanism:** the blue-grey road became more saturated than
  `ROAD_S_MAX` (90): median saturation 104-113, so 92-94% of the road
  dropped out of the road mask.
  - The flare was then found late: 0.86-0.90 m ahead on 4-10 frames, against
    1.16 m on about 70 frames with the colour corrected.
  - So the pass started late, from the crossing line at s −0.76 and −0.93
    instead of the flare at −1.30 to −1.34.
  - Every frame that showed the sign came before the pass started, so
    sign reading (decision 024) saw nothing.

Turned down:

- **A pre-flight check on idle lane conf:** it depends on where the robot is
  placed. 155658 showed 0.32 before a run that worked; 155841 showed 0.57
  before the one that failed.
- **An automatic check on every start-up:** the user prefers a manual check
  to run when the light is new.

The threshold comes from the first 30 frames of every recording from
2026-12-01 to 12-08:

| Recordings | Share turned away | Outcome |
| --- | --- | --- |
| `155850`, `155916` | 96-97% | missed the sign |
| `run_20261201_211613` | 87% | pass started late, −1.05 m |
| Every other run that worked | 0-83% | worked |
| `run_20261205_174235`, `tapedpass_20261205_160504` | 97%, 91% | outcome not checked |

## Affects

- `hal/exposure.py` (`lock_info`, `lock_text`), `hal/camera.py`
  (`get_colour`), `loop_log.py`, `run_recorder.py`, `main.py`,
  `tools/tune_colors.py` (`--check`), `tools/menu.py`, `config.py`
  (`COLOUR_CHECK_FRAMES`, `COLOUR_CHECK_REJECT_MAX`).
- DESIGN.md: lighting, sensor errors, P2b, tools, configuration.
- Still to do, from logged locks in room light and daylight: whether fixed
  colour gains would be steadier than auto white balance at start-up, and
  whether `ROAD_S_MAX` can be widened (P2c). That would make the masks
  tolerate a bluer lock instead of only detecting one.
- Why that lock came out bluer is unknown: the lock happens about 9 s before
  recording starts, and its values weren't logged until now.

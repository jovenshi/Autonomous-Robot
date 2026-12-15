# 058: Lane Centering speaks no zone

- **Date:** 2026-12-15
- **Status:** decided (the owner's choice; supersedes 051's and 052's "Lane Centering speaks every zone")

## Decision

In LANE_CENTRE no zone phrase (`ZONE_PHRASES`) is spoken:
`LANE_CENTRE_SPOKEN_ZONES` is empty. Each zone is still shown (the zone strip)
and printed. What the robot does, the offset phrases and the end of the course
are still spoken.

## Why

- The owner asked for Lane Centering to stop saying "Entering intersection"
  and the other junction phrases, and chose all zones over a few.
- Station 3 scores lane centring, recovery and the end mat, not the zones.
  With no judging pause the zone phrases were late or replaced anyway (051).
- A list in `config.py` beside `DRIVE_SPOKEN_ZONES`, read by the same `only`
  filter in the announcer, rather than a new mode check.

## Affects

- Code: `config.py` (`LANE_CENTRE_SPOKEN_ZONES`), `ui/announcer.py` (`update`).
- Tests: `test_operator.py` (`EVERY_ZONE` is now DRIVE_PAUSED),
  `test_lane_centre.py`.
- DESIGN.md: Run modes (LANE_CENTRE row), Display and operator controls
  (Spoken), Configuration.

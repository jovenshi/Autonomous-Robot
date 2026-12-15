# 056: DRIVE does not say "Lane reacquired"

- **Date:** 2026-12-15
- **Status:** decided (the owner's choice)

## Decision

In DRIVE the REACQUIRE → LANE_FOLLOW phrase, "Lane reacquired", is not spoken
(`DRIVE_SILENT_STATES`). Lane Centering still speaks it; every other action
phrase is unchanged.

## Why

- The owner asked for it to be removed from DRIVE.
- A list in `config.py` beside `DRIVE_SPOKEN_ZONES`, rather than deleting the
  phrase, keeps it for Lane Centering, whose station scores the lane.

## Affects

- Code: `config.py` (`DRIVE_SILENT_STATES`), `ui/announcer.py`
  (`_note_action`).
- Tests: `test_operator.py`, `test_drive_junction.py`.
- DESIGN.md: Display and operator controls (Spoken), Configuration.

# 060: DRIVE says "Entering" and "Exiting"

- **Date:** 2026-12-15
- **Status:** decided (the owner's choice)

## Decision

In DRIVE the two spoken zones (decision 052) say "Entering" and "Exiting",
without "intersection". `DRIVE_SPOKEN_ZONES` becomes a map from zone to its
spoken words. The screen, the terminal print and every other mode (the
intersection quiz, Drive with Pauses) keep `ZONE_PHRASES`, "Entering
intersection" and "Exiting intersection".

## Why

- The owner asked for "intersection" to be removed from DRIVE's
  announcements.
- One map in place of the list of spoken zones lists each zone once with its
  words. The alternative, a second list of DRIVE wordings beside
  `DRIVE_SPOKEN_ZONES`, would name each zone twice.
- The announcer speaks them from their own clips ("drive_zone"), which still
  wait as zones: one waiting at a time, replaced by a newer one.

## Affects

- Code: `config.py` (`DRIVE_SPOKEN_ZONES`), `ui/announcer.py` (`prepare`,
  `update`, `_note`).
- Tests: `test_operator.py`, `test_drive_junction.py`.
- DESIGN.md: Run modes (DRIVE row), Spoken, Configuration, open questions.
- To hear on the course over the motors, at 0.3.

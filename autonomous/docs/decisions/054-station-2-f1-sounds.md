# 054: F1 sounds in the Manual Course mode

- **Date:** 2026-12-15
- **Status:** decided (the owner's call; interval, folder, names and volume are the owner's policy values)

## Decision

- While Manual Course (Station 2) is selected and the robot is in IDLE, one
  of five F1 sounds plays at a random moment `F1_INTERVAL_S` (8-15 s; first
  10-25 s, shortened by the owner after listening) after
  the last one started (or after the mode was picked), never the same one
  twice in a row: engine fly-by, gear upshifts, pit-stop wheel gun, a radio
  beep and "Box box", five start-light beeps and a launch rev.
- They are generated in code (`ui/f1_sounds.py`: numpy and wave, one short
  generator each; "Box box" by text2wave, as the phrases) at start-up in the
  operator process, into `AUDIO_DIR/F1_DIR`, and reused on later starts. A WAV
  of the same name dropped into that folder is used instead. A name added to
  `F1_FILES` with no generator is played once its WAV is dropped in.
- They play through the announcer's player at `F1_VOLUME`, never over a
  phrase (a phrase waiting goes first; one that comes during a sound waits),
  and a mode change cuts a sound that is playing.

## Why

- The owner wants the Manual Course to sound like F1. The Station 2 sheet
  scores only the driving (tape accuracy, smoothness, pace), so the sounds
  earn no points there.
- **Generated, not downloaded:** nothing to license or fetch, and a sound
  can still be swapped for a real recording by dropping in a WAV.
- **The announcer plays them:** it already owns the one player and the "one
  sound at a time" timing (`busy_until`); a second player would talk over the
  phrases. The volume is set per sound with the course player's own queued
  `set_volume`, so a dropped-in WAV plays at `F1_VOLUME` too.
- **Timed start to start:** a sound due while another plays waits for it
  (`busy_until`), so they never run into each other at any interval.
- A file already there is never made again, so a changed generator needs
  the old file deleted; this is what keeps a dropped-in WAV.

## Affects

- Code: `ui/f1_sounds.py` (new), `ui/announcer.py` (`_prepare_f1`,
  `_note_f1`, `_play_next`), `config.py` (`F1_INTERVAL_S`, `F1_DIR`,
  `F1_FILES`, `F1_BOX_BOX_TEXT`, `F1_VOLUME`).
- Tests: `test_f1_sounds.py` (new), `test_operator.py` (`FakePlayer` logs
  volume and stop; `prepare` renders "Box box").
- DESIGN.md: Run modes, ui table, Spoken (F1 sounds), Configuration, open
  questions.
- To check on the robot: the sounds audible over the motors; set
  `F1_VOLUME` by ear.

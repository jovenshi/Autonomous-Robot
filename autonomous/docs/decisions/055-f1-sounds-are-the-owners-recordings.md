# 055: The F1 sounds are the owner's recordings; nothing is generated

- **Date:** 2026-12-15
- **Status:** decided (the owner's call; supersedes 054's generated sounds)

## Decision

- The robot plays only the owner's WAVs in `AUDIO_DIR/F1_DIR`, named in
  `F1_FILES`. The generators, the "Box box" render (`F1_BOX_BOX_TEXT`) and
  the code that wrote WAVs are removed; `ui/f1_sounds.py` keeps only
  `F1Schedule`.
- A file that is missing or can't be read as a WAV (16-bit PCM) is left
  out, with a message at start-up; the others still play.
- Everything else in 054 stays: 8-15 s start to start, no repeat, never over
  a phrase, `F1_VOLUME`, cut on a mode change.

## Why

- The owner didn't like the generated sounds and has five recordings
  (1.1-4.8 s, mono 16-bit at 22,050 Hz), dropped in under the same names.
- With the generators kept, a deleted recording would come back as a
  generated sound at the next start; now it is simply left out.
- **Not done:** keeping the recordings in git. `AUDIO_DIR` is git-ignored
  (the phrases are rendered there), so they live on the robot only, and
  where they came from decides whether they may go into the repository.
  Back them up off the robot.

## Affects

- Code: `ui/f1_sounds.py`, `ui/announcer.py` (`_prepare_f1`), `config.py`
  (`F1_BOX_BOX_TEXT` removed, comments).
- Tests: `test_f1_sounds.py` (stand-in WAVs; nothing generated; a missing
  or broken WAV left out), `test_operator.py`.
- DESIGN.md: ui table, Run modes, Spoken (F1 sounds), Configuration.

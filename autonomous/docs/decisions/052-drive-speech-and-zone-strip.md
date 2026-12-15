# 052: DRIVE speaks Entering and Exiting; a zone strip shows every zone

- **Date:** 2026-12-15
- **Status:** decided (the owner's choices; supersedes 047's "every zone spoken")

## Decision

- **Speech:** in DRIVE only the zones in `DRIVE_SPOKEN_ZONES` (ENTERING,
  EXITING; the owner's policy) are spoken. The intersection quiz and Lane
  Centering speak every zone. Sign and action phrases are unchanged, and so is
  the one-phrase-at-a-time queue.
- **Zone strip:** during a pass the banner's right side shows six cells (Read,
  Pause, Enter, Turn, Exit, Cont.; `ZONE_STRIP_LABELS`): the current one filled
  yellow, passed ones ticked green, the rest muted. It replaces the banner's
  "Zone: ..." text on every view, in every mode with a location. Replay draws
  the same at the top of its telemetry panel, from the loop log.
- **Station 4 line-up** (DESIGN.md, Run modes): the rear axle at least 1.5 m
  before the junction centre; the far limit per sign is to measure. A test
  checks that STOP then START clears the held sign, the pass and `road_yaw`.

## Why

- **Speech:** with every zone spoken and no judging pause, Turn zone and
  Exiting were often replaced unspoken and Entering came 1.3 s late (047).
  With only two, simulated at 0.3 with the robot's WAVs: Entering 1.0 s into
  its 1.5 s zone, Exiting 0.8 s into its 1.0 s zone, neither replaced.
- **The display:** the screen draws the newest packet at `UI_HZ` (10 Hz). In
  the December DRIVE loop logs PAUSE showed for a median 0.33 s (3 frames),
  under 0.3 s in 36 of 210 passes, down to one frame; TURN under 0.3 s in 16
  of 182. Two zones were never shown, both skipped in a 1.7-2 s loop stall; no
  camera fix skipped one (side fixes are gated to a few cm). A pass that starts
  late never shows its first zones.
- **A strip over a hold time:** zones only move forward, so the passed zones
  follow from the current one: no state, no lag, and replay needs no new log
  column. A minimum hold per zone was turned down: the banner would lag the
  robot by up to about 0.7 s and a skipped zone would still be missing.
- **In the banner:** on every view; the CAMERA view's behaviour box keeps its
  zone and s line. Placing it on the front image was turned down (decision
  048 found every place there covers something).
- **Station 4 note:** its Location/Lane score asks for the "relevant phases"
  (approach, pause zone, entry, turn/action zone, exit, continued travel);
  they are all shown, two are spoken.

## Affects

- Code: `config.py` (`DRIVE_SPOKEN_ZONES`, `ZONE_STRIP_LABELS`),
  `ui/announcer.py` (`_note`'s `only`), `ui/panels.py` (`STRIP_ZONES`,
  `zone_strip`, `draw_zone_strip`; `zone_label` removed),
  `tools/replay_screen.py` (`_zone_and_s`, the telemetry panel).
- Tests: `test_operator.py`, `test_drive_junction.py` (the closed straight
  run's speech and strip; STOP then START), `test_intersection_quiz.py`,
  `test_lane_centre.py`, `test_replay_screen.py`.
- DESIGN.md: Run modes (DRIVE row, lining up a run), Display and operator
  controls (zone strip, Spoken), Configuration, open questions.
- To check on the robot: Entering and Exiting audible over the motors and in
  their zones at 0.3; the strip readable on the 7" screen; the Station 4
  start distances.

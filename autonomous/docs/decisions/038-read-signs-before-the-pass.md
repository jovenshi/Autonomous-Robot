# 038: DRIVE reads the next sign from past the last junction

- **Date:** 2026-12-09
- **Status:** decided (supersedes 024's reading window and when the held sign clears)

## Decision

In DRIVE, signs are read for the junction ahead:
- in LANE_FOLLOW between passes;
- in LANE_FOLLOW once a decided pass is past its junction (`turn_point_ready`,
  TURN zone on);
- in a pass not yet decided, in LANE_FOLLOW and APPROACH, until DECIDE.

Never through the junction itself (DECIDE, STOP_HOLD, TURN, CROSS,
REACQUIRE). The newest voted sign (not NONE) is held for the next DECIDE,
across a pass ending or being lost; DECIDE uses it up, and a new run clears
it. `SIGN_READ_START_M` is gone.

## Why

- **The window was too short for some signs:** in `run_20261209_233423`
  (two laps of right turns, both fixes of decisions 036 and 037), the
  junction after the T-junction missed its sign in lap 1 and read it in lap
  2. Replaying lap 2: the sign reads RIGHT (margin about 3.0) steadily from
  about s −1.5, in the last pass's CONTINUE, but reading only opened with the
  pass at −1.30, and this sign leaves the view at about −1.17. That left
  about 13 cm, 0.4-0.55 s, 4-5 readings at `SIGN_HZ`; the voter needs 3 in a
  row and one NONE broke it in lap 1 (READ_SIGN began at −1.12 there: the
  sign had left the view).
- **Held across the pass change:** a sign read in the last pass's CONTINUE
  must survive that pass ending; clearing it when DECIDE uses it keeps it
  from reaching the junction after. The DECIDE after STOP_HOLD still gives
  `DEFAULT_ACTION` (a served PAUSE and no sign choose the same).
- **Safe to read past the junction:** the junction just passed has its sign
  before it; after CROSS it is behind the robot, and after a turn out of the
  front camera's view. Reading is off from DECIDE to LANE_FOLLOW, so the
  voter is reset between junctions.
- **CPU:** the intersection quiz already reads signs through a whole run.
- **Also considered:** reading faster (`SIGN_HZ` 10 → 30: more readings in
  the same 13 cm, more CPU, and the window stays as short).
- **Side effect:** a sign that leaves the view between passes sets the
  location tracker's sign cut, so READ_SIGN (and DRIVE's APPROACH) starts at
  the next pass's start. That only slows the robot to `APPROACH_SPEED` a
  little earlier; the quiz has always read signs there.

## Affects

- **Code:** `behavior/state_machine.py` (`_latch_sign`, `_reading_signs`,
  `_decide`); `config.py` (`SIGN_READ_START_M` removed).
- **Tests:** `test_drive_junction.py` (the reading window, a sign read past
  the junction used at the next, held through a lost pass, a used sign not
  carried on).
- **DESIGN.md:** run modes (when DRIVE reads signs), action-location cue,
  configuration.
- **Course check** (`run_20261209_234715`, three laps of right turns): all
  12 junctions read RIGHT and turned. 7 of 12 votes came before their pass
  started (0.03-1.23 s earlier, in LANE_FOLLOW past the last junction or
  between passes); the junction after the T-junction was voted 0.60 / 1.23 /
  0.10 s before its pass on the three laps.

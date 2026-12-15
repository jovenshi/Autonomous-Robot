# 059: A lost lane drives on, holding heading; the override

- **Date:** 2026-12-15
- **Status:** decided (the owner's choices; the caps are the owner's policy, not measured). Supersedes 049's standing still

## Decision

- **The hold:** SEARCH (decision 049) first drives on with `hold_steer` on
  `road_yaw` at `APPROACH_SPEED`, the lane controller reset, for
  `SEARCH_HOLD_M` (0.50 m, timed as the left turn's diagonal: the learned
  speed, else `TURN_SPEED_FALLBACK_MPS_PER_UNIT`) or `SEARCH_HOLD_MAX_S`
  (2.5 s) of driving if sooner; judging pauses are not counted. Then 049's
  stopped search: pivot to face `road_yaw`, wait up to `LANE_SEARCH_TIMEOUT_S`
  (counted from the hold's end), SAFE_STOP "lane lost". The trigger, the
  lane-found handoff and the no-IMU stop are 049's.
- **The shape:** a phase of SEARCH, `Behaviour.search_phase` = hold, pivot,
  wait (set by `Behaviour`, carried out by `drive_for_state`, decision 012),
  not a new State. `UiPacket` carries it and the override.
- **During the hold:** a pass reaching READ_SIGN goes on as from LANE_FOLLOW
  (APPROACH, which holds `road_yaw` itself on a weak lane, decision 037, then
  DECIDE; never a pass already decided); the end mat is looked for (→
  FINISHED); DRIVE reads signs as in LANE_FOLLOW. None of these in the
  stopped search.
- **Every mode** SEARCH runs in (DRIVE, Lane Centering, Drive with Pauses,
  the intersection quiz): no mode check.
- **Speech and display:** entering SEARCH says "Lane lost, holding heading";
  the hold ending without the lane, "Searching for the lane"; "Lane found"
  unchanged. The behaviour box shows HOLDING HEADING, then SEARCHING.
- **The override:** a toggle on PS5 Circle, the `o` key (display and
  terminal) and an OVERRIDE button on the screen, obeyed in every state and
  mode, kept across runs, off at start-up. While on, the hold has no cap and
  SEARCH never stops "lane lost": the robot holds `road_yaw` until the lane
  is back, a junction pass, the end mat or STOP. Switched on in the stopped
  search, the hold starts again; switched off past the cap, the hold ends at
  once and the stopped search follows. Every other stop is unchanged (IMU
  and motor faults, and "lane lost" with no IMU or `road_yaw`: nothing to
  hold). Shown (OVERRIDE on the banner, the button amber), spoken ("Override
  on" / "Override off", every mode), printed and logged (`override` column).

## Why

- The final's rubric scores a stop as zero (Station 3: "zero for absent or
  unsuccessful behavior"; Station 5 scores course completed and speed), and
  an operator is always watching during testing and can stop the robot.
  A glare patch, worn tape or an empty stretch shouldn't end the run.
- **A phase, not a State:** 049 made SEARCH the state for a lost lane; the
  loop log's `state`, `STATE_PHRASES` and the behaviour box carry it already.
  The loop log needs no new column for the phase: in SEARCH, `speed` > 0 is
  the hold (replay draws HOLDING HEADING from it).
- **`APPROACH_SPEED`:** the speed of the other two `road_yaw` holds
  (APPROACH's and FINISHED's), and `_approach_time_s` already turns a
  distance into a time at it, so there is no second speed estimate.
- **The junction and end-mat checks:** SEARCH starts at s ≤ −0.93 from
  LANE_FOLLOW (READ_SIGN would have made it APPROACH), so 0.5 m reaches PAUSE
  or ENTERING but not the centre; from REACQUIRE after CROSS (s ≥ +0.35) it
  reaches the end mat, about 1 m past the last junction. Unchecked, the hold
  would skip DECIDE's place and the sign, and stop blind on the mat.
- **Simulated** (the closed-loop rendered straight, before building): ten
  knock and push cases (±18°, 0-0.3 m, both together) recovered with and
  without the hold; a 0.4 m push failed either way (the hold added 1.7 cm).
  A sideways push is found as before, once the robot stops facing the road,
  about 2 s and 0.5 m later; the worst case before SAFE_STOP is about 7.6 s
  (0.5 + 2.1 + 5.0) against 5.5.
- **Turned down:** a new State (more entries for the same motion); holding
  only in DRIVE_MODES (one more check, the owner chose everywhere).
- **The override, the owner's call:** for test runs, where the owner would
  rather stop the robot by hand than have it stop itself. Circle was free
  (decision 050). Only "lane lost": the other stops (wrong branch, lane not
  reacquired, the turn faults) say something is wrong, not just unseen.

## Affects

- Code: `behavior/state_machine.py` (`search_phase`, `_start_search`,
  `_on_search`, `_end_search_hold`, `_search_holding`, `_reading_signs`,
  `_end_mat_ahead`, the override in `_apply_commands`), `control/command.py`,
  `config.py` (`SEARCH_HOLD_M`, `SEARCH_HOLD_MAX_S`, `STATE_PHRASES`,
  `PS5_BUTTONS`), `robot_types.py` (`UiCommand.OVERRIDE`, `UiPacket`),
  `ui/link.py`, `ui/announcer.py`, `ui/panels.py`, `ui/screen.py`,
  `loop_log.py` (`override`), `main.py`, `tools/replay_screen.py`.
- Tests: `test_lane_search.py`, `test_control.py`, `test_operator.py`,
  `test_ui.py`, `test_loop_log.py`, `test_main.py`, `test_replay_screen.py`.
- DESIGN.md: Sensor errors, Data types, the state table and Always, End of
  the course, Motor authority, Failure outcomes, Display and operator
  controls, Spoken, Configuration.
- To check on the robot: the line covered for 30 cm on a straight (carries
  through); for a metre (stops after about 50 cm); the phrase heard over the
  motors at 0.3; the override held past the cap and stopped with STOP.

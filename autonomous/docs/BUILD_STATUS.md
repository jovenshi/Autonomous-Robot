# Build status: design vs code (nonconformity log)

Taken **2026-11-30** at commit **`a9c1adf`** (branch `turn-and-side-cam`).
Checked against the Oct 9 `docs/DESIGN.md` plus the approved departures in
`docs/quiz3_plan.md` (both since folded into the rewritten DESIGN.md), and against the coding rules (functions under 100 lines,
no duplicate helpers or variables, colour tests only in `perception/color.py`,
architecture preserved, tested before merging, nothing guessed). This file
lists only where the two differ; anything not listed matches.

## Summary

- **Tests:** 598 passed, 3 failed at the snapshot (`python -m pytest test`
  from `autonomous/`, on the Pi, 80 s): `test_side.py::test_real_side_frames`
  on the old-mount `truth_2` frames (row 3). After P2: 603 passed; after P3: 608; after turn step 1: 620; after row 42: 626; after DRIVE sign reading: 633; after turn step 2: 638.
- **Function length:** none over 100 lines (checked with `ast` over every
  `.py` file outside `test/`).
- **Colour tests:** all thresholds are applied in `perception/color.py`; one
  extra HSV conversion lives in `side_surface.py` (row 15).
- **Counts:** 5 bugs, 3 not built, 10 rule breaches, 10 naming, 14 dead code
  (row 41 added in P1, row 42 in turn step 1).
  **Open now:** 2 bugs, 0 not built, 4 rule breaches, 8 naming, 4 dead code.
  Closed in the cleanup PR (P1): 13 fixed (rows 10-13, 23, 26-32, 34) and 2 kept
  on purpose (rows 35, 36). Closed in P2: rows 2, 3. Closed in P3: row 8 fixed, row 9
  kept on purpose (decision 012). Closed with the cruise speed change: row 40.
  Closed in turn step 1: row 7. Closed in its own PR: row 42. Closed in turn step 2:
  rows 5, 6.
  "Not built" is a fifth category used here for designed states that raise.
- **Biggest items:** side fixes are on with old-mount values (row 1); a
  missing or invalid IMU is not yet a fault in the IMU-steered states (row 4,
  turn step 3).
- **Side camera recordings:** new mount: `run_20261201_210216` / `210251`
  (room light, driving through one junction) and `tapedpass_20261205_160504`
  (pushed through a junction, about 2 s at -0.50, -0.30, -0.10, 0.00 and
  +0.25 m, rear axle). For P4's plain straight: `210216` side seq 194-308 and
  466-576 (grass only), 324-336 (a dark mat seam, no road).

Severity: **bug** = wrong behaviour now or a failing test. **not built** =
designed, raises if reached. **rule breach** = breaks a coding rule.
**naming** = a name or text that says something untrue. **dead code** =
nothing reaches it, or it only served a dropped design item.

## Nonconformities

| # | file:line | Design item or rule | What's wrong | Severity | Suggested fix |
| --- | --- | --- | --- | --- | --- |
| 1 | `config.py:289` | Location service: side fixes | `SIDE_FIXES_ENABLED = True`, with `SIDE_BOX` and `SIDE_EDGES_M` (-0.25, +0.12) measured on the old side mount. On the new mount the band's edges fall at other s, and each accepted edge moves s by up to `SIDE_FIX_GATE_M` (0.10 m) | bug | Phase 3: mark the edges unmeasured; the tracker turns side fixes off with a log line until they are measured again |
| 2 | `config.py:145-146`, `tools/tune_colors.py:157-158` | "The black-road threshold is recomputed every frame" (Otsu, clamped) | `ROAD_V_T_MIN = ROAD_V_T_MAX = 146` fixes the cut. `tune_colors` writes equal values when the road and not-road taps overlap. The side camera then reads grass as road | bug, **fixed** (P2) | Otsu clamped to 60-170, from the `tune_colors --survey` of the test-room recordings (raw Otsu 64-192). The top is held at 170 by the side camera's test frames, which are synthetic (grass V 175); recheck on the daylight recordings (P2c, decision 023: `tools/compare_cuts.py`), and split the clamp per camera in P4 if the front's Otsu goes above 170. `tune_colors` no longer sets the limits from taps: overlapping taps are reported, not written (decision 022) |
| 3 | `test/test_side.py:55-65` | Test before merging | 3 cases fail (truth_2 frames 423, 523, 808: road fraction 0.70 / 0.68 / 0.75, expected 0 / 0.21 / 0) because of row 2 | bug, **fixed** (P2) | They pass with the adaptive cut; the xfail marks are removed. P4 replaces the frames with ones from the new mount |
| 4 | `behavior/state_machine.py:136-138`, `control/command.py:35` | Course: missing or stale heading data is a defined fault | Only a *stale* IMU sample stops CROSS. A missing IMU (`imu is None`) or `valid = False` is not a fault: CROSS then drives with steer 0 | bug | One "heading unusable" test (missing, invalid or stale) for the IMU-steered states, giving a named SAFE_STOP reason (turn plan step 3) |
| 5 | `behavior/state_machine.py` (`_handler`) | DECIDE, STOP_HOLD, TURN handlers | Built in turn step 1: DECIDE (resolved in the step it is entered) and STOP_HOLD. TURN still falls through to `_not_built`, which raises `NotImplementedError`; DECIDE sends LEFT and RIGHT to SAFE_STOP "turn not built" instead, so nothing enters TURN | not built, **fixed** (turn step 2) | DECIDE, STOP_HOLD (turn step 1) and TURN (advance, pivot, settle, `after_turn`) are built; nothing raises |
| 6 | `control/command.py:37` | `drive_for_state` for TURN | Raises `NotImplementedError` | not built, **fixed** (turn step 2) | `drive_for_state` drives TURN by its phase: advance `hold_steer` at `APPROACH_SPEED`, pivot `turn_steer` at `TURN_SPEED` |
| 7 | `behavior/state_machine.py:70` | Junctions in normal driving | The `LocationObs` is used only in QUIZ_INTERSECTION. In DRIVE the robot lane-follows through every junction and a voted sign never acts | not built, **fixed** (turn step 1) | The location is fed in DRIVE (decision 008); DECIDE runs on reaching the PAUSE zone. Zones are still shown and spoken in the quiz only |
| 8 | `behavior/state_machine.py:76-86`, `control/command.py:23-29` | One motion selector per update (course motor-authority table) | The recovery pivot (`RECOVER_DEG`) is not a State. `Behaviour._recovering` and `drive_for_state` each test `off_road_deg` separately, so `drive_for_state` pivots while the state still says LANE_FOLLOW | rule breach, **fixed** (P3) | `Behaviour.step` sets `recovering` once (fresh IMU, lane state); `drive_for_state` only carries it out (decision 012) |
| 9 | `main.py:295-299`, `control/manual.py:44` | One motion selector per update; one mixer | Hand driving replaces the `drive_for_state` command afterwards in `control_step`, and is mixed by the course's `manual_drive.mix`, not `control/mixer.mix` (no `STEER_TRIM` or deadband lift) | rule breach, **kept on purpose** (P3) | Approved exception (decision 012): hand driving may replace the command in `control_step`; a STOP zeroes the motors and locks it out until both triggers are released (`ManualControl.stop`) |
| 10 | `main.py:62`, `control/command.py:13`, `control/speed_governor.py:12`, `behavior/state_machine.py:29` | No duplicate variables | `_LANE_STATES` is defined 4 times | rule breach, **fixed** (P1) | One `LANE_STATES` in `robot_types.py`, next to `State`, imported |
| 11 | `control/manual.py:17`, `ui/gamepad.py:23`, `ui/panels.py:27` | No duplicate variables | `MANUAL_STATES`, `START_STATES`, `HAND_STATES` are the same tuple (IDLE, SAFE_STOP) three times | rule breach, **fixed** (P1) | One `WAITING_STATES` in `robot_types.py`, imported |
| 12 | `tools/replay.py:228`, `tools/replay_screen.py:616` | No duplicate helpers | Two `open_model` functions doing the same thing (load the sign model, or None with a note) | rule breach, **fixed** (P1) | One `perception/signs.open_sign_model` for these and `main._open_sign_model`; each caller passes its own message |
| 13 | `tools/replay_screen.py:76`, `tools/steer_report.py:318` | No duplicate helpers | Two `read_loop_log` functions that both parse the loop-log CSV and skip `#` lines | rule breach, **fixed** (P1) | One `loop_log.read_loop_log`; `steer_report.latency_columns` picks its columns from it |
| 14 | `tools/replay.py:56` (`tools/debug_draw.py`) | One drawing module (`ui/overlay.py`) shared by display and replay | Replay still draws the lane with the stop-gap `debug_draw.py` | rule breach | Move lane drawing to `ui/overlay.py`, delete `debug_draw.py` |
| 15 | `perception/side_surface.py:46` | Colour work in `color.py`; masks made once per frame | `_mean_v` converts the side frame to HSV a second time (`make_side_masks` already did) | rule breach | `make_side_masks` returns `mean_v` as `make_front_masks` does (Phase 3, with the skirt excluded) |
| 16 | core functions with no direct test: `estimation/road_yaw.py:24` `off_road_deg`, `behavior/state_machine.py:257` `set_hand_driven`, `estimation/health.py:52` `fps_min`, `perception/color.py:64, 88, 103` (`mask_dash`, `mask_dark_lines`, `roi_brightness`; `road_v_cut` has had its own test since P2), `perception/front_lane.py:86, 111` (`band_to_ground`, `fit_rms`), `perception/signs.py:153` `make_hog`, `ui/overlay.py:102, 121` | Test before merging | Each is covered only through its callers. About 120 public functions in `tools/` are named in no test either (most in `calibrate.py`, `steer_report.py`, `guide_draw.py`, `replay_screen.py`) | rule breach (minor) | Add direct tests for the core ones; tools as they change |
| 17 | `behavior/state_machine.py:168`, `robot_types.py:261` | Names say what they mean | `turn_point_ready` means "reached the TURN zone" but `_pass_target` uses it to mean "past the junction" (it is reached only after the APPROACH and CROSS zones are ruled out) | naming | Rename, or test the zone and position directly |
| 18 | `tools/guide_draw.py:134` / `ui/panels.py:59` (`draw_banner`); `tools/replay.py:153` / `tools/side_fixes.py:117` (`save_picture`) | Names say what they mean | Same name, different jobs | naming | Rename one of each pair |
| 19 | `perception/location.py:40-43` | Docstring | Says the front camera sees 0.71-1.66 m; since the 2026-11-15 calibration it is 0.66-1.29 m | naming | Fix the text |
| 20 | `main.py:19`, `tools/replay.py:16`, `test/test_*.py` (7 docstrings) | Docstrings | "Run from the robot/ folder ... pytest tests": the folder is `autonomous/`, the tests `test/` | naming | Fix the text |
| 21 | `config.py:372` | Comment | `SABER_BAUD` "must match the DIP switches": the 2x12's baud is set by command 15, not DIP switches | naming | Fix the comment |
| 22 | `config.py:335-336` | `MEASURED` means measured | `ADVANCE_AFTER_OPENING_S` (0.4) and `ADVANCE_AFTER_LINE_S` (0.8) say "MEASURED on the course" but are the design's start values, and nothing uses them yet | naming | `ADVANCE_AFTER_LINE_S`: mark as a start value to measure (turn plan step 2). `ADVANCE_AFTER_OPENING_S`: see row 30 |
| 23 | 16 references in 14 files (`main.py`, `config.py`, `perception/*.py`, `behavior/state_machine.py`, `estimation/location.py`, 7 tests) | Docs the code points to | They cite `docs/quiz3_plan.md` / `junction_plan.md`, now folded into DESIGN.md and deleted | naming, **fixed** (P1) | Repointed to DESIGN.md sections (15 files; 16 references). The sign model's white-panel note cited a section DESIGN.md doesn't keep, so its citation was dropped |
| 24 | `docs/DESIGN.md` throughout | Design names match the code | The design still uses `types.py`, `behaviour/`, `tests/`, `ui/process.py`, `Warning`, `intersection.py`, `side_lane.py`, `IntersectionObs`, `STOP`, `approach_score`, views Status/Front/Side/Split | naming | Phase 2 rewrite uses the code's names |
| 25 | `docs/DESIGN.md` (side camera sections) | Design matches the hardware | Describes a down-facing side camera measuring the road edge, fused lateral, `SideBias`, `LaneFilter`, opening and edge-back cues; none can exist with the outward-facing mount | naming | Phase 2 rewrite |
| 26 | `main.py:259`, `estimation/lane_fusion.py:18-37, 59-75` | Side lateral fusion (dropped) | `fuse_lane` is always called with `side=None`; `side_to_axle`, the side branch and `cam_gap_m` are unreachable in production | dead code, **fixed** (P1) | `fuse_lane(front, now, cfg)`; `side_to_axle`, `_usable_side`, `_cam_gap` and the side branch removed |
| 27 | `robot_types.py:203-211, 217` | Side lateral fusion (dropped) | `SideLaneObs` is never produced; `SideResult.side` is always None | dead code, **fixed** (P1) | Both removed |
| 28 | `robot_types.py:245`, `estimation/health.py:74`, `ui/panels.py:220` | Side lateral fusion (dropped) | `LaneEstimate.cam_gap_m` is always None, so `CAMS_DISAGREE` can never fire and the "cam gap" row always shows "--" | dead code, **fixed** (P1) | Field, `CAMS_DISAGREE`, `_cams_disagree` and the row removed |
| 29 | `ui/overlay.py:71-75`, `config.py:51-54` | Side lateral fusion (dropped) | `SIDE_ROWS`, `SIDE_ROAD_ON_LEFT`, `SIDE_M_PER_PX` are unused; `SIDE_TARGET_PX` only draws a side-lane target column | dead code, **fixed** (P1) | All four removed, with `draw_side_overlay`; the side box is drawn by `draw_annotations` |
| 30 | `config.py:335` | Opening cue (dropped) | `ADVANCE_AFTER_OPENING_S`: the side camera can't see an opening on the right, so this cue doesn't exist | dead code, **fixed** (P1) | Removed |
| 31 | `config.py:192` | `is_opening` (never built) | `SIDE_GREEN_MIN_FRAC` is unused | dead code, **fixed** (P1) | Removed |
| 32 | `config.py:323-324` | Side lateral fusion (dropped) | `CAM_GAP_WARN_M`, `FUSE_GAP_MIN_CONF` only serve the dead side branch and row 28 | dead code, **fixed** (P1) | Both removed |
| 33 | `perception/color.py:23, 138-143` | Side surface by road mask only | `make_side_masks` also builds `mask_green`, which `side_surface.py` throws away (the webcam's grass fails it); production never uses `mask_green` | dead code | `make_side_masks` returns the road mask (and `mean_v`); keep `mask_green` only if the new mount's colours pass it. P1 kept `mask_green` (owner's call); decide in Phase 3 |
| 34 | `robot_types.py:165`, `perception/location.py:198` | `LocationEvidence.side_surface` | Always None: the side result goes to the tracker directly | dead code, **fixed** (P1) | Removed |
| 35 | `robot_types.py:105` | `Surface.YELLOW` | Never produced (no YELLOW fix) | dead code, **kept** (P1) | Kept: assist (b) needs the side camera to see the yellow crossing line (decisions 002, 013) |
| 36 | `robot_types.py:259-260`, `estimation/location.py:288` | `sign_read_ready`, `pause_point_ready` | Set, never read | dead code, `sign_read_ready` **fixed**, `pause_point_ready` **kept** (P1) | `sign_read_ready` removed. `pause_point_ready` kept: it becomes the DECIDE trigger in turn plan step 1 (decisions 009, 013) |
| 37 | `config.py:255` | `JUNCTION_CORNER_M` | Read only by tests and comments since the zones were taped | dead code | Keep as a documented course measurement or remove; tests use it |
| 38 | `config.py:333, 343` | TURN (not built) | `TURN_SPEED`, `TURN_TIMEOUT_S` are unused until TURN exists | dead code (pending) | Used by turn plan steps 2-3 |
| 39 | `control/command.py:14` | DECIDE runs for one step | DECIDE is in `_STOPPED_STATES`, so it sends speed 0 for one loop between APPROACH and TURN / CROSS | dead code (pending) | Settle with turn plan step 1 |
| 40 | `config.py:309-310` | Every value's reason recorded in `config.py` | `CRUISE_SPEED` = 0.2 is below `APPROACH_SPEED` = 0.3 (and `CROSS_SPEED`, `REACQUIRE_SPEED` = 0.3), so the robot speeds up approaching a junction. Set from 0.6 to 0.2 in 4ba6dde (2026-10-26, "Latest work from the pi") with no reason; the approach speed has been 0.3 from the start | naming, **fixed** | `CRUISE_SPEED` set to 0.3, matching `APPROACH_SPEED`; the reason is in `config.py` and DESIGN.md |
| 41 | `tools/weave_report.py:25`, `tools/lane_sim.py:142` | No duplicate helpers | Two more loop-log readers beside `loop_log.read_loop_log`: `weave_report.read_log` (also returns the gains line) and an inline reader in `lane_sim`. Found in P1, left out to keep that PR to the approved list | rule breach | Read the rows with `loop_log.read_loop_log`; `weave_report` keeps reading its gains line |
| 42 | `perception/location.py:90` (`_on_wide_road`) | Location service: crossing-line cue | On `run_20261201_211550` (seq 2411-2490) and `run_20261201_211613` (seq 3070-3131) the robot approaches a real junction (flare cue correct, 0.7-1.1 m) but no frame gives a crossing cue: the cross line's dashes cover 78-84% of the width, above `CROSS_LINE_MIN_FRAC`, but the road mask is speckled (raw Otsu 110-148), so the road's span at those rows never reaches the cross road's width and `_on_wide_road` is False. Same with the fixed cut of 146, so not from P2. Without it, s comes from the flare and dashes only | bug, **fixed** | `_on_wide_road` closes the road mask's holes up to `CROSS_ROAD_CLOSE_PX` = 11 (TUNED) before the width test. 211550: crossing cue on 80 frames from 1.26 m; 211613: 46 from 1.09 m (7 px: only from 0.88 m). 210216 / 210251: same range (1.29-0.66 m), more frames (101 / 86 against 68 / 68). No crossing or flare cue on `test/data/seam/`; six of these frames are in `test/data/crossing/` |

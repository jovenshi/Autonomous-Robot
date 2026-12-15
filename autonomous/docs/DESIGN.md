# Autonomous Driving System: Design

Updated 2026-12-14. This file is the design: how the robot works now and what is
planned. Settled decisions are in `docs/decisions/`; where the code differs from
this file, `docs/BUILD_STATUS.md` says so. Items marked **(planned)** are not
built yet; **(proposed)** names and values still need agreeing.

## Overview

The robot straddles the yellow centre line of a mat course under a 30 Hz control
loop. The front camera tracks the line, reads signs and locates junctions; the
IMU, re-anchored to the road by the front camera, holds headings and times
turns. A location service turns the junction cues into the rear axle's position
along the road and the course's zones. A behaviour state machine chooses one
motion per loop; at the end of the course it drives onto the black end mat and
stops there (End of the course). An operator process runs the display, the PS5 controller and
speech, and an optional vision worker process takes the location and sign image
work off the control process.

### Hardware

| Part | Detail | Role |
| --- | --- | --- |
| Front camera | Raspberry Pi Camera Module 3 (CSI), high on the centreline, facing forward; Picamera2, manual focus | Lane offset and heading, junction cues, dash odometry, signs. Sees the ground 0.66-1.29 m ahead of the rear axle |
| Side camera | USB webcam (Sonix), on the back-right of the battery: lens about 15.6 cm above the mat, 8 cm right of the centreline, 4 cm ahead of the rear axle, facing straight out to the right, tilted about 40° down, **mounted on its side** (decision 001). MJPG, captured at 1024 × 768 and shrunk to 320 × 240 | Junction opening (road/grass), the far side of the cross road (grass returns), the pivot point (`axle_line_x`). No lateral steering |
| IMU | BNO055 on I²C (0x28), IMUPLUS mode (magnetometer off) | Yaw for holding headings and turning; yaw rate for steering damping |
| Drive | Two rear drive wheels on a Sabertooth 2x12 (packetized serial, address 128, SLA battery); omni wheel in front | Differential drive; turns pivot about the rear-axle midpoint |
| Display | Official 7" touch display, 800 × 480 | Status, camera views with annotations, controls |
| PS5 controller | Read by the operator process (course `PS5_Controller`) | START, STOP, modes, record, driving by hand while stopped |
| Speaker | USB sound card (course `USB_SoundController`) | Speaks zones and signs |
| Software | Python 3.11 on the Pi, OpenCV, NumPy, Picamera2, pyserial, pygame (operator process only), Pillow | — |

### Driving geometry

- **Target line:** the robot's centreline sits over the yellow dashed line. Road
  width `ROAD_WIDTH_M` = 0.305 m.
- **Reference point:** the rear-axle midpoint. Lateral error, the location
  service's s and the front camera's ground distances are all measured there.
- **Pivot point:** with only the rear wheels driven and an omni wheel in front,
  the robot rotates about the rear-axle midpoint. For a 90° turn the rear axle is
  brought over the junction centre (s = 0) before pivoting, so the robot finishes
  on the new road's line. Because the robot drives on the centre line, the same
  advance works for left and right turns.
- **Junctions** are four-way pluses with rounded corners: both roads' dashed
  centre lines run through the centre.

### Key design decisions

1. **Lateral position from the front camera alone.** The side camera's mount
   can't see the road edge on a straight (decision 001), so steering uses the
   front camera plus the IMU's yaw rate.
2. **The IMU is re-anchored to the road.** On straight road with a confident
   lane lock, `road_yaw` = IMU yaw + camera heading error is blended in
   continuously. Turn and crossing targets come from `road_yaw`, so gyro drift
   only matters for the few seconds since the last anchor. Each run starts with
   no road direction.
3. **A location service places the robot at junctions.** s is the rear axle's
   distance from the junction centre, set from the crossing line, the road's
   flare, dash odometry and the side camera's edges; the course's zones follow
   from s.
4. **Turns are a service under one controller** (Week 13 brief): IMU-guided
   baseline first, camera assists behind flags (decision 002).
5. **Colour tests are built for changing light**: hue, saturation and ratios, a
   per-frame road threshold, a relative white threshold, exposure locked.
6. **Signs are found by their outline and read by HOG + a linear SVM** trained
   on the course's own signs, voted over several frames.
7. **Nothing slow sits in the control path.** Drawing, speech and the PS5
   controller run in the operator process; optional vision work in the vision
   worker; the Sabertooth's serial timeout stops the motors if the program stops
   sending.

### How the coding rules shape the design

- **Under 100 lines:** every function has one job; `process_*`, `control_step`
  and `run_ui` only call smaller functions.
- **No duplicate helpers or variables:** colour tests live only in
  `perception/color.py`, drawing in `ui/overlay.py` (shared with replay), and
  every tunable only in `config.py`.
- **Preserve the architecture:** blocks exchange only the types in
  `robot_types.py`, so a block can be rewritten without touching its neighbours.
- **Test before merging:** every perception and control function runs on
  recorded or synthetic data with the hardware faked (`./run_tests.sh`
  from `autonomous/`).
- **No guessing:** unmeasured values are `None` or marked as start values;
  open points are listed in Assumptions and open questions.

## Processes and threads

| Process / thread | Work | Rate | Budget |
| --- | --- | --- | --- |
| Control process, main thread | `control_step`: fusion, road yaw, location, health, behaviour, drive, mix, Sabertooth, UI packet, loop log | 30 Hz (`CONTROL_HZ`) | < 4 ms |
| Control process, `cam_front` thread | Capture, masks, lane; with the vision worker off, also location evidence and signs (`process_vision`) | 30 fps | about 5 ms lane only, 11-12 ms with vision |
| Control process, `cam_side` thread | Capture, surface box (`process_side_frame`) | about 19 fps | small |
| Control process, IMU thread | Read, gate, unwrap, drift correction | 50 Hz | < 2 ms |
| Operator process (`run_ui`) | Display, taps and keys, PS5 controller, announcer | 10 Hz (`UI_HZ`) | own core |
| Vision worker (`VISION_WORKER_ENABLED`, off by default) | `process_vision` on frames shared by the camera thread | as frames arrive | 9-11 ms per frame (measured) |

The control process never imports pygame. Each camera thread writes one result
per frame into a `LatestValue` slot; the loop takes the newest and drops
anything older than `MAX_OBS_AGE_S`. The operator process gets packets through
a one-slot queue (`put_nowait`, dropped when full) and sends commands back
through a small queue. The vision worker reads a shared-memory frame
(`hal/shared_frame.py`) and returns results through a one-slot queue; a stale or
dead worker only raises `VISION_STALE`.

### Efficiency rules

- Capture small: front 640 × 480 with lane and location work on a 320 × 240
  copy and sign crops from the full frame; side 320 × 240 (shrunk from the whole
  sensor).
- Work on regions only; make each frame's masks once and share them.
- Vectorised OpenCV and NumPy only; no per-pixel Python loops.
- Newest value wins; nothing queues.
- USB: one-frame buffer, continuous reads, opened by `/dev/v4l/by-id/…`.
- Front exposure and white balance off auto (`EXPOSURE_MODE`): locked after
  warm-up, or exposure managed in small steps on plain road. The colour lock
  matters more than the exposure (decision 027); a manual colour check is run in
  new lighting (P2b).

## Sensor errors and how the design handles them

**IMU drift, layer by layer:** magnetometer off (IMUPLUS); drift measured while
still (IDLE, STOP_HOLD) and subtracted; `road_yaw` re-anchored on straights; a
turn uses the IMU for a few seconds only.

**Lighting, layer by layer:** the course has room lights and daylight from
windows, which changes during a run (decision 021). Exposure and white balance
are off auto on the front camera, locked after warm-up. The masks don't depend
on brightness (hue, saturation and ratio tests, a per-frame road cut), but they
do depend on the colour lock: a bluer one makes the blue-grey road more
saturated. At the old `ROAD_S_MAX` of 90 the road mask lost it, the flare came
late and the sign was missed (decision 027); the front camera's limit is now 110,
which keeps the bluest locks seen so far, while the side camera keeps its own
`SIDE_ROAD_S_MAX` of 90 (decision 028). In new lighting the colour check
(`python -m tools.tune_colors --check`, COLOUR CHECK in the tools menu) is run
with the robot on the road; it fails when `ROAD_S_MAX` turns away more than
`COLOUR_CHECK_REJECT_MAX` of the road (a lock as blue as those of 2026-12-08:
little margin left), and prints what the lock took. Each lock
is also printed at start-up, on the loop log's first line and in each front
recording's `meta.json`. The front camera's road cut is recomputed every frame between
limits set from an Otsu survey of recordings (`tools/tune_colors.py --survey`,
`tools/compare_cuts.py`), in room light and in daylight (P2c, decision 028): in
daylight only sun glare straight into the lens takes it above the top, and the
lane found there without the clamp is wrong. The side camera's band has its
own cut, judged against the grass (Side camera, decision 031). The white threshold is relative to the frame; colours are
tuned from taps (`tools/tune_colors.py`).

| Sensor | What goes wrong | How the design handles it | Warning |
| --- | --- | --- | --- |
| IMU | Gyro drift | Still-drift subtraction, camera-anchored `road_yaw` | IMU_DRIFT_HIGH, ROAD_YAW_STALE |
| IMU | Motor fields on the magnetometer | IMUPLUS mode | — |
| IMU | Spikes or failed reads | Plausibility gate holds the last good value; `valid=False` after `IMU_MAX_REJECTS`; IMU-steered states stop on a missing, invalid or stale IMU (turn service) | IMU_INVALID |
| IMU | Gyro not calibrated at power-up | IDLE waits for `calib_gyro` = 3, or `IMU_CALIB_WAIT_S` | IMU_NOT_CALIBRATED |
| Front camera | Light changes, glare; a colour lock that makes the road too saturated | Hue/saturation/ratio tests, per-frame road threshold, locked exposure and white balance; the colour check in new lighting (`tune_colors --check`) | CAM_TOO_DARK, CAM_TOO_BRIGHT, LANE_CONF_LOW |
| Front camera | Gaps between dashes | Road-edge midpoint per band | — |
| Front camera | Line out of view: a knock, a sideways push, glare, worn tape, frames lost | SEARCH drives on, holding `road_yaw`, for up to `SEARCH_HOLD_M` / `SEARCH_HOLD_MAX_S`; then faces `road_yaw` and waits up to `LANE_SEARCH_TIMEOUT_S` for the lane (LANE_FOLLOW, REACQUIRE; decisions 049, 059); the operator's override takes the cap and the stop away; the recovery pivot past `RECOVER_DEG` | LANE_CONF_LOW |
| Front camera | The black end mat is one tone: the road cut splits it about in half and the lane is built from false edges (conf up to 0.77, lateral up to ±0.6 m) | The end mat is recognised by what it lacks (no grass, no yellow, not bright), not by the road mask; FINISHED then holds `road_yaw` instead of following the lane (End of the course) | — |
| Front camera | Stray yellow (crossing line, signs, yellowish grass) | Search window around the last fit, outlier-resistant fit; junction cues count only yellow on road | — |
| Front camera | Mat seams and washed-out road read as a junction | Flare needs several widened strips, a normal-width base (`FLARE_BASE_MIN_M`-`FLARE_BASE_MAX_M`); green is never front-camera road | — |
| Side camera | Washed-out webcam colours (grass fails any green test) | The surface box is judged by darkness and saturation alone | — |
| Side camera | Auto exposure only (manual settings unconfirmed), gain 0: road V 60-133 and grass 155-215 between runs; the white floor beyond the mat pulls the grass down | The band's cut comes from the band alone, with a grass reference carried between frames (`side_v_cut`); brightness not judged; fps monitored against its own minimum | CAM_FPS_LOW |
| Side camera | The robot's own parts (a blue block, a cable) fill the bottom of the upright view | `SIDE_SKIRT`: never road, left out of `mean_v`, greyed on the view | — |
| Vision worker | Slow or dead | Control loop carries on; location holds | VISION_STALE |
| Drive | Unequal motors, slip, scrub | Closed-loop lane control; turns closed on yaw; measured trim and deadband in `mix` | — |
| Drive | Program crash or cable fault | Sabertooth serial timeout; `shutdown` stops the motors first | MOTOR_SERIAL_ERROR |
| Pi | Loop overrun | Counted and shown | LOOP_OVERRUN |

## Data types passed between blocks

All in `robot_types.py`. Every result carries `t` (`time.monotonic()`) and the
`seq` of the frame it came from.

**Sign conventions:** lateral error + = rear axle right of the yellow line;
heading error + = robot points right of the road; steer + = turn left; yaw + =
counter-clockwise (left); `road_yaw = yaw + heading error`; s + = past the
junction centre.

| Type | Fields (units) | Made by → used by |
| --- | --- | --- |
| `Frame` | `image` (BGR uint8), `t`, `seq`, `cam_id` ('front' / 'side') | camera thread → perception |
| `FrontMasks` | `bgr`, `hsv`, `yellow`, `road`, `white`, `red` (sign frames only), `scale`, `mean_v`, `grass` | `make_front_masks` → lane, location, signs |
| `FrontLaneObs` | `lateral_m`, `heading_err_rad`, `conf` (0-1), `centre_pts_px`, `line_px`, `t`, `seq` | `process_front_lane` → fusion, overlay, dash search |
| `Annotation` | `kind` (RECT, LINE, POINT, TEXT), `pts` (view px), `text`, `colour`, `cam_id` | perception → `ui/overlay.draw_annotations` |
| `LocationEvidence` | `crossing_dist_m`, `flare_dist_m` (m ahead of the rear axle, or None), `annotations`, `dash_dists_m`, `t`, `seq` | `process_location` → `LocationTracker` |
| `SignObs` | `sign`, `score` (SVM margin), `bbox` (full-frame px), `roi`, `scores`, `annotations`, `t`, `seq` | `process_signs` → `SignVoter`, overlay |
| `SignModel` | `hog`, `weights`, `biases`, `classes` | `load_sign_model` → `process_signs` |
| `VisionResult` | `location`, `sign`, `t`, `seq` | `process_vision` → control loop |
| `FrontResult` | `view` (320 × 240), `lane`, `location`, `sign`, `mean_v`, `t`, `seq`, `end_mat` (the far rows look like the end mat) | front thread → front slot |
| `SideResult` | `view` (upright, skirt greyed), `mean_v`, `t`, `seq`, `surface`, `annotations`, `road_frac`, `grass_v` (the band's grass reference, passed to the next frame), `axle_line_x_m` (the cross road's line ahead of the rear axle, m; None: not seen) | `process_side_frame` → location tracker, display, log |
| `ImuSample` | `yaw_deg`, `yaw_rate_dps`, `valid`, `calib_gyro` (0-3), `drift_dps`, `t` | `ImuReader` → road yaw, behaviour, controllers |
| `LaneEstimate` | `lateral_err_m`, `heading_err_rad`, `conf`, `t` | `fuse_lane` → controllers, behaviour, road yaw |
| `RoadYaw` | `yaw_deg`, `t_anchor`, `valid` | `RoadYawTracker` → behaviour, controllers, display |
| `LocationObs` | `zone`, `pause_point_ready`, `turn_point_ready`, `dist_to_centre_m` (= -s), `conf`, `source`, `side_edge`, `side_error_m`, `t`, `speed_mps_per_unit` (learned from dash travel; None if never taught or stale, `LOCATION_SPEED_STALE_S`) | `LocationTracker` → behaviour (a left turn's timed diagonal), display, log |
| `SignVote` | `sign`, `bbox` (median of recent boxes), `since_t` | `SignVoter` → behaviour, display, announcer |
| `DriveCmd` | `speed` (0-1), `steer` (-1 to 1) | `drive_for_state` / `ManualControl` → `mix` |
| `MotorCmd` | `left`, `right` (-1 to 1) | `mix` → `SabertoothDriver` |
| `ManualInput` | `r2`, `l2`, `stick_x`, `t` | operator process → `ManualControl` |
| `RecordStatus` | `name`, `started_t`, `saved`, `dropped` | `RunRecorder` → display |
| `UiPacket` | `t`, `state`, `stop_reason`, `drive`, `motor`, `lane`, `road_yaw`, `imu`, `sign_vote`, `fps`, `overruns`, `warnings`, `front`, `side`, `mode`, `location`, `recording`, `manual`, and from `Behaviour`: `state_t`, `turn_direction`, `turn_phase`, `recovering`, `finish_phase` (decision 045), `search_phase`, `override` (decision 059) | `make_ui_packet` → operator process |

**Enums:** `SignType` NONE, PAUSE, LEFT, RIGHT, STRAIGHT · `Action` PAUSE, LEFT,
RIGHT, STRAIGHT · `State` IDLE, LANE_FOLLOW, APPROACH, DECIDE, STOP_HOLD, TURN,
CROSS, REACQUIRE, SAFE_STOP, FINISHED · `Zone` CONTINUE, READ_SIGN, PAUSE, ENTERING, TURN,
EXITING · `RunMode` DRIVE, QUIZ_INTERSECTION, QUIZ_SIGNS, MANUAL_COURSE, LANE_CENTRE, DRIVE_PAUSED · `Surface` GRASS,
ROAD, YELLOW (YELLOW: the side camera seeing the crossing line, for assist b) ·
`AnnotationKind` · `HealthWarning` IMU_INVALID, IMU_NOT_CALIBRATED,
IMU_DRIFT_HIGH, ROAD_YAW_STALE, CAM_FPS_LOW, CAM_TOO_DARK, CAM_TOO_BRIGHT,
LANE_CONF_LOW, LOOP_OVERRUN, MOTOR_SERIAL_ERROR, VISION_STALE · `UiCommand`
START, STOP, NEXT_VIEW, MODE_DRIVE, MODE_INTERSECTION, MODE_SIGNS, MODE_MANUAL, MODE_LANE,
MODE_DRIVE_PAUSED, RECORD. `DRIVE_MODES` = DRIVE, LANE_CENTRE, DRIVE_PAUSED: the modes on DRIVE's path
(DECIDE at each junction, what the robot does spoken).

**`LatestValue[T]`** holds one item behind a lock (slots `front`, `side`,
`imu`). Three `threading.Event` flags carry decisions to other threads:
`signs_enabled`, `exposure_hold` and `drift_request` (a process Event when the
vision worker reads `signs_enabled`).

## Modules and functions

```
autonomous/
├── main.py              build_system, control_step, run, shutdown
├── config.py            every tunable
├── robot_types.py       dataclasses, enums, LatestValue
├── loop_log.py          one CSV row per control loop
├── run_recorder.py      RunRecorder: record a run's camera frames
├── hal/                 camera.py, exposure.py, imu.py, sabertooth.py, shared_frame.py
├── perception/          color.py, pipeline.py, front_lane.py, location.py, signs.py,
│                        side_surface.py, worker.py
├── estimation/          lane_fusion.py, location.py, road_yaw.py, health.py
├── behavior/            sign_voter.py, state_machine.py
├── control/             lane_controller.py, turn_controller.py, speed_governor.py,
│                        command.py, mixer.py, manual.py
├── ui/                  link.py, screen.py, panels.py, overlay.py, text.py,
│                        gamepad.py, announcer.py, course.py
├── models/              sign_svm.npz (tools/train_signs.py)
├── tools/               see Testing and tools
└── test/                pytest; real frames in test/data/
```

### hal/

| Function | Job |
| --- | --- |
| `CameraStream(source, process_fn, slot, name, cfg)`: `start`, `stop`, `fps`, `_loop` | One camera thread: read → stamp `t`, `seq` → `process_fn` → slot; a frame whose processing raises is skipped and counted |
| `CsiSource(cam_num, size, cfg)`: `open`, `read`, `get_exposure`, `get_colour`, `set_exposure`, `close` | Picamera2, `queue=False`, focus locked at `FRONT_LENS_POSITION` |
| `UsbSource(device_path, size, fourcc, cfg, capture_size)`: same six (`get_colour` is empty) | V4L2 by path, one-frame buffer, auto exposure; a larger capture is shrunk to `size` (INTER_AREA). Frames stay as the webcam gives them (recordings too); side perception turns them upright |
| `ExposureControl(source, name, cfg)`: `lock_after_warmup`, `manage_step`, `lock_info` | `EXPOSURE_MODE` 'locked' / 'managed' / 'auto'; front camera only. `lock_info` records what the lock took (auto-exposure's exposure and gain before the cap, the values set, the brightness, colour gains, colour temperature, lux, digital gain); printed at start-up, on the loop log's first line (`lock_<key>=<value>`) and in each front recording's `meta.json` (`exposure_lock`) |
| `ImuReader(slot, drift_request, cfg)`: `start`, `close`, `read_raw` | BNO055 in IMUPLUS; first good heading = yaw 0; plausibility and sanity gates; drift measured while `drift_request` is set (after `IMU_DRIFT_SETTLE_S`, windows of `IMU_STILL_S`) |
| `SabertoothDriver(port, baud, address, cfg)`: `open`, `set`, `stop`, `close` | Packetized serial; `open` waits `SABER_STARTUP_WAIT_S`, sets the serial timeout (command 14) and the stored deadband (command 17); `set` sends both motors every loop; latches `serial_error` |
| `SharedFrame`: `create`, `attach`, `handle`, `publish`, `wait`, `read`, `close` | Shared-memory frame plus the lane's fitted line, for the vision worker |

**Sabertooth setup (confirmed):** 2x12, packetized serial, address 128, 9600
baud (factory; changed only by command 15), Pi TX to S1, grounds joined, SLA
battery; channels and inverts confirmed on the bench. S2 is an active-low stop
input. The serial timeout is not stored, so `open` sends it every run.

### perception/color.py: the only place colour tests are applied

| Function | Job |
| --- | --- |
| `mask_yellow(hsv, cfg)` | Hue range plus minimum saturation and brightness |
| `road_v_cut(hsv, roi, cfg)` | Otsu on the region's V, clamped to `ROAD_V_T_MIN`-`ROAD_V_T_MAX` |
| `mask_grass(hsv, cfg)` | The front camera's grass: hues `ROAD_GREEN_H_MIN`-`ROAD_GREEN_H_MAX` at saturation ≥ `ROAD_GREEN_S_MIN` |
| `mask_road(hsv, roi, cfg, v_cut=None, drop_green=True, s_max=None, grass=None)` | Dark and unsaturated (saturation up to `s_max`, default `ROAD_S_MAX`; the side camera passes `SIDE_ROAD_S_MAX`); with `drop_green`, grass (`mask_grass`, or the `grass` mask passed in) is never road (front camera: dull grass beyond a seam). The side camera passes `drop_green=False` |
| `mask_dash(img, cfg)` | Lab b* ≥ `DASH_LAB_B_MIN`: our dashes, even washed out |
| `mask_side_yellow(hsv, cfg)` | Side camera: yellow hue, S ≥ `SIDE_YELLOW_S_MIN` and a white top-hat ≥ `SIDE_YELLOW_CONTRAST_V`: the cross road's pale dashes, not pale grass |
| `mask_white(hsv, cfg)`, `mask_red(hsv, cfg)` | White relative to the frame's bright percentile; red's two hue ranges |
| `mask_dark_lines(img, cfg)` | Thin dark lines (black-hat): sign outlines |
| `roi_brightness(hsv, roi)` | Mean V |
| `front_lane_roi(cfg, w, h)` | Rows covered by `FRONT_BANDS` |
| `make_front_masks(frame, cfg, with_signs=False)` | Downscale and convert once; the grass mask once, shared by the road mask and `end_mat_view`; white and red only for sign frames |
| `end_mat_view(masks, cfg)` | The far rows (the `END_FAR_BANDS` farthest `FRONT_BANDS`) look like the end mat: at most `END_GRASS_MAX_FRAC` grass, `END_YELLOW_MAX_FRAC` yellow and `END_BRIGHT_MAX_FRAC` brighter than `ROAD_V_T_MAX` (End of the course) |
| `side_v_cut(v_band, grass_v, cfg)` | The side band's road cut and the grass reference for the next frame: Otsu on the band; two-toned (class means `SIDE_TWO_TONE_GAP_V` apart or more) → its cut, the light class is the grass; one tone → road only if darker than `SIDE_GRASS_REL` × the reference (None on the first frame: the band's median) |
| `make_side_masks(image, cfg, grass_v=None)` | The upright side frame → (road mask, mean V, grass reference): dark by `side_v_cut`, saturation up to `SIDE_ROAD_S_MAX`; `SIDE_SKIRT` never road and left out of the mean V |

### perception/pipeline.py and worker.py

| Function | Job |
| --- | --- |
| `process_front_frame(frame, signs_enabled, cfg, tracker, sign_model, pacer, with_vision=True)` | Front thread entry: masks, lane, `end_mat_view`, then `process_vision` unless the worker does it |
| `process_vision(frame, line_px, signs_enabled, cfg, sign_model, pacer, masks)` | Location evidence, and signs paced at `SIGN_HZ` (`SignPacer`) |
| `start_worker`, `run_worker`, `stop_worker`, `take_result`, `put_latest` | Vision worker process; one-slot results queue |

### perception/front_lane.py

| Function | Job |
| --- | --- |
| `find_yellow_x(yellow_band, min_px, window_px, prefer_x)` | Densest yellow column in a band, or None |
| `find_road_edges(road_band, seed_x, min_px, cfg)` | Edges of the continuous road stretch around a seed column; small gaps bridged |
| `road_span(road_band, min_px, cfg)` | Widest road stretch (also used by the flare test) |
| `centre_in_band(yellow_x, left_x, right_x, half_road_px)` | Yellow if found, else the road's middle, else one edge ± half the road |
| `band_to_ground(x_px, band, img_cx)` | Pixel → (forward, lateral) m from the rear axle |
| `fit_robust(points_m, weights, cfg)` | Weighted line fit; drops the worst point while it misses a fit of the others by more than `LANE_OUTLIER_M` |
| `line_to_errors(fit)` | Lateral at the rear axle and heading |
| `LaneTracker`: `window_fit`, `update` | Search window from the last confident fit |
| `process_front_lane(masks, cfg, t, seq, tracker)` | All bands → fit → `FrontLaneObs`; conf from bands found and fit error |

### perception/location.py: front-camera junction cues

| Function | Job |
| --- | --- |
| `row_to_metres(row, cfg)` | Lane-size row → m ahead of the rear axle, between band centres only |
| `yellow_on_road(yellow, road)` | Yellow with road on both sides in its row (painted lines lie on road) |
| `crossing_line_row(yellow, road, cfg)` | Nearest row where the cross road's dashed line, gaps closed and a few rows either side searched, covers `CROSS_LINE_MIN_FRAC` of the width, on road `CROSS_ROAD_EXTRA_M` wider than ours (its speckle holes closed up to `CROSS_ROAD_CLOSE_PX` first) |
| `road_widening(road, yellow, cfg)`, `flare_row(widening, cfg)` | Road width per strip against the bottom of the view; the flare needs `FLARE_WIDE_STRIPS` strips `FLARE_MIN_M` wider and a normal base |
| `dash_positions(dash_mask, line_px, cfg)` | Our own dashes along the fitted line, as m ahead |
| `process_location(masks, cfg, t, seq, line_px)` | → `LocationEvidence` with annotations |

### perception/signs.py

The signs are white cards with a thin black outline (about 1.33 wide to tall)
around an arrow or, for PAUSE, a red octagon. They stand front-left, about 1
inch off the ground, at the far-left corner of the junction.

| Function | Job |
| --- | --- |
| `sign_roi`, `sign_boxes(frame, scale, cfg)` | Search `SIGN_ROI`; outline candidates, padded by `SIGN_BBOX_PAD_FRAC` |
| `find_sign_candidates(line_mask, cfg)` | Outlines whose hull is a well-filled rectangle of the card's aspect, mostly empty inside, not cut by the region's edge |
| `pick_sign`, `crop_sign`, `normalise_crop` | Largest candidate; crop from the full frame; grey, `SIGN_CROP_PX`, CLAHE (training uses the same function) |
| `make_hog`, `hog_features`, `load_sign_model`, `classify_sign` | HOG (1,764 values) and a linear SVM in NumPy; returns (sign, margin, scores) |
| `red_check(crop_hsv, cfg)` | PAUSE also needs `SIGN_RED_MIN_FRAC` red |
| `process_signs(frame, masks, model, cfg)` | → `SignObs`; NONE under `SIGN_MARGIN_MIN`; without a model, candidates only |
| `outline_box`, `scale_box`, `sign_label` | Drawing helpers: the box on the black outline, between image sizes, the label |

Training (laptop, scikit-learn): record with `tools/record.py`, crop with
`tools/collect_signs.py` (`--all`, `--random N` for NONE), sort into
`signs_data/<class>/`, train with `tools/train_signs.py` (augmented, never
flipped, held out by recording), copy `models/sign_svm.npz` to the Pi.

### perception/side_surface.py

| Function | Job |
| --- | --- |
| `classify_surface(road_mask, cfg)` | Road fraction of `SIDE_BOX`; ROAD at ≥ `SIDE_ROAD_MIN_FRAC`, GRASS at ≤ `SIDE_GRASS_MAX_FRAC`, mixed between |
| `process_side_frame(frame, cfg, grass_v=None)` | Side thread entry: turns the frame upright (`upright`, `SIDE_ROTATE`) → `SideResult` with the skirt greyed and the box drawn in its class colour; the caller passes the last result's `grass_v` (`main`, the replay screen, `tools/side_fixes.py`) |
| `axle_line_x(image, cfg)` | The cross road's yellow line, as m ahead of the rear axle, and its annotations (the dashes used in `SIDE_LINE_COLOUR`, "line +4.8 cm"); None without `SIDE_GROUND_H`, with too few dashes in line or with the line tilted (see Side camera) |
| `side_dashes(mask, cfg)`, `fit_axle_line(ground, cfg)` | Its steps: dash blobs → ground centres; the line with the most distinct dashes → their mean forward |

### estimation/

| Function | Job |
| --- | --- |
| `is_fresh(obj, now, cfg)` | `t` within `MAX_OBS_AGE_S` |
| `fuse_lane(front, now, cfg)` | The front lane at the rear axle as a `LaneEstimate` (front camera only) |
| `RoadYawTracker`: `update(imu, lane, state, now)`, `after_turn(direction)`, `reset()`, `get()` | Anchors in LANE_FOLLOW and APPROACH with conf ≥ `ROAD_YAW_MIN_CONF` and yaw rate < `ROAD_YAW_MAX_RATE_DPS`; turns ±90° with the robot; reset at each run start |
| `off_road_deg(imu, road_yaw)` | Degrees to turn back to the road, or None |
| `LocationTracker`: `update(evidence, speed_cmd, now, sign, side)`, `get`, `reset`, `learned_speed` | The location service (next section) |
| `check_health(front, side, imu, lane, road_yaw, fps, overruns, motor_error, now, cfg, vision_age)` | One test per `HealthWarning`; each camera has its own fps minimum (`fps_min`) |

### behavior/

| Function | Job |
| --- | --- |
| `SignVoter`: `add(obs)`, `decided()`, `reset()` | `SIGN_VOTES_NEEDED` in a row; holds the decision until `SIGN_CLEAR_FRAMES` NONE or another sign wins; median box |
| `Behaviour(cfg, signs_enabled, exposure_hold, drift_request)`: `step(front, side, lane, road_yaw, sign, imu, commands, motor_error, now, location)` | Order: judging pause, commands, recovery, safety, the end of the course, then the state's handler. See Behaviour state machine |
| `choose_action(sign, stop_done, cfg)` | Sign → action; this junction's PAUSE already served → STRAIGHT; no sign → `DEFAULT_ACTION` (RIGHT, decision 042) |

### control/

| Function | Job |
| --- | --- |
| `LaneController.update(est, yaw_rate_dps, dt, speed)`, `reset()` | `KP_LAT`·lateral + `KH`·heading − `KD_YAW`·yaw rate, clamped then smoothed |
| `turn_steer(yaw, target, yaw_rate, cfg)` | P on yaw error (`TURN_KP`), capped at `TURN_MAX_STEER`; outside `TURN_TOL_DEG` at least `TURN_MIN_STEER`, or `TURN_BREAKAWAY_STEER` while turning slower than `TURN_STALL_DPS` (stopped short: decision 044); inside it 0 (decision 026) |
| `turn_done(yaw, target, yaw_rate, settled, cfg)` | Baseline: within `TURN_TOL_DEG` and turning slower than `TURN_SETTLE_MAX_DPS` for `TURN_SETTLE_FRAMES` loops in a row → (done, settled) |
| `lane_lined_up(lane, conf_min, cfg)` | A lane (`LaneEstimate` or `FrontLaneObs`) with conf ≥ `conf_min` and heading error under `TURN_HANDOFF_DEG`: REACQUIRE's handoff, assist (a) and `vision_turn_steer` |
| `front_assist_done(yaw, target, lane, run, cfg)` | Assist (a): within `TURN_HANDOFF_DEG` of the target with the lane lined up at `TURN_HANDOFF_CONF`, `TURN_SETTLE_FRAMES` loops in a row → (done, run). Last pivot only, with `TURN_FRONT_ASSIST_ENABLED` |
| `vision_turn_steer(front, direction, cfg)` | Pivot at `VISION_TURN_STEER` until the front camera sees the line. Kept but not used: an IMU lost mid-turn is a SAFE_STOP (decision 019) until this is tested like an assist |
| `hold_steer(yaw, target, cfg)` | Gentle P (`HOLD_KP`) to hold `road_yaw` |
| `target_speed(state, est, cfg)` | Base speed per state × conf factor × heading factor (lane states) |
| `drive_for_state(state, est, imu, behaviour, lane_ctrl, front, cfg, road_yaw)` | The one motion selector: one `DriveCmd` per loop for the state (see Turn service, Motor authority) |
| `mix(cmd, cfg)` | Wheels from speed and steer, with measured `STEER_TRIM` and `STEER_DEADBAND` |
| `ManualControl`: `take`, `stop`, `step(state, imu, now)` | Driving by hand in IDLE and SAFE_STOP (approved exception, decision 012); `stop` (every STOP) locks it out until both triggers are released |

### ui/ (operator process) and main.py

| Function | Job |
| --- | --- |
| `start_ui`, `stop_ui`, `make_ui_packet`, `send`, `read_commands`, `read_ui` | Main-process side of the operator link |
| `run_ui(packet_q, cmd_q, cfg)` | Operator process loop: every packet → screen and announcer; newest → `Screen.draw` → input → next phrase |
| `Screen`: `update`, `draw`, `next_view`, `handle_input` | Views DRIVE, CAMERA, DIAGNOSTIC; banner; control column |
| `draw_annotations`, `draw_front_overlay`, `draw_sign_overlay`, `draw_sign_panel` | Overlays (also used by replay) |
| `Gamepad.poll(events)` | PS5 buttons → `UiCommand`s (a held button once); triggers and stick → `ManualInput` |
| `Announcer`: `prepare`, `update`, `close` | Zone, sign and action phrases (every packet), one at a time; Station 2's F1 sounds between them |
| `ui/f1_sounds.py`: `F1Schedule` | When the next F1 sound (the owner's WAVs in `AUDIO_DIR/F1_DIR`) is due, and which (decisions 054, 055) |
| `build_system`, `control_step`, `run`, `shutdown` | Build everything; one loop step; fixed rate; motors stopped first on exit, with Ctrl-C ignored once shutdown starts so every step runs |
| `RunRecorder`, `LoopLog` | Run recordings (`tools/record.py` format); one CSV row per loop, ending with the SAFE_STOP reason (`stop_reason`), REACQUIRE's driving time (`reacquire_s`), the side camera's line (`axle_line_x_m`) and the IMU's yaw minus `road_yaw` (`yaw_off_road_deg`, from `off_road_deg`; empty without a fresh IMU or an anchored road; decision 049) and the override (`override`, 1 or 0; decision 059). In SEARCH, `speed` > 0 is the hold, 0 with a steer the pivot, 0 and 0 the wait |

## Location service

s is the rear axle's distance along the road from the junction centre in
metres, negative before it. s = 0 is the rear axle over the cross road's centre
line, which is the junction centre (decision 007).

**Sources, best first, on each new front frame:**

1. **Crossing line:** s = −`crossing_dist_m`. Seen from 1.29 m to 0.66 m ahead.
   Within a pass a fix more than `LOCATION_BACK_MAX_M` behind s is ignored.
2. **Flare:** s = −(`flare_dist_m` + `FLARE_TO_CENTRE_M`). Ignored once the
   crossing line has fixed s in the pass, and it never moves s back.
3. **Dash odometry:** s += how far our own line's dashes slid since the last
   frame (`dash_travel`). Measures real motion.
4. **Learned speed:** s += learned m/s per unit × speed command, when dashes
   can't be matched. Lowers `conf` (`LOCATION_DR_CONF_M`).
5. Else s holds.

**Side camera edges:** the side box's road fraction crossing `SIDE_EDGE_FRAC`
upwards (ENTRY: the cross road coming into the band) and downwards (EXIT: the
far side's grass coming in) is compared with the estimate at that moment
(interpolated between front frames); with `SIDE_FIXES_ENABLED` the difference
corrects s, once per edge per pass, within `SIDE_FIX_GATE_M`. An edge with no
value in `SIDE_EDGES_M` is neither used nor reported, and `main.py` says so at
start. On the new mount they are ENTRY −0.258 m and EXIT +0.086 m (P4b,
measured with the robot placed on tape marks); `TURN_PIVOT_S_M` is measured
again with them: unchanged (decision 031).

**Pass:** starts after `LOCATION_START_FRAMES` frames in a row with a camera
fix; ends at `LOCATION_PASS_END_M`, or earlier on the first camera fix in the
CONTINUE zone after the junction. The front camera sees 0.66-1.29 m ahead, so
a fix there is the next junction. With junctions 1.83 m apart (the demo
course's shortest), its pass, and DRIVE's sign reading, then start at about
−1.28 m instead of −0.75 m (decision 036). Junctions closer than about 1.64 m
are seen in EXITING, where the fix is ignored, and start late. Outside a pass
the zone is CONTINUE and s is None. A run must start where the crossing line comes into view (more than
0.66 m before the junction).

**Accuracy** (tape, recordings truth_1 and truth_2, side fixes off): within
about 2 cm up to the last crossing-line fix; through the junction the dashes
undercount, so at the true centre the estimate reads 2-6 cm short.

### Zones

The zone is where s + `ZONE_REF_X_M` (0: the rear axle decides) falls among
`ZONE_BOUNDS_M`, measured on the mat with a tape. Zones only move forward within
a pass.

| Zone | Starts at s (m) | Notes |
| --- | --- | --- |
| Read the sign | when the sign is cut off by the front camera's view, else −0.93 (`READ_SIGN_LATEST_M`) | Sign box within `SIGN_CUT_EDGE_PX` of the edge, then `SIGN_CUT_READINGS` readings with none |
| Pause zone | −0.65 | DECIDE runs here (decision 009) |
| Entering intersection | −0.55 | |
| Turn zone | −0.10 | The pivot (s = 0) falls inside it |
| Exiting intersection | +0.05 | |
| Continue travel | +0.35 | |

`LocationObs.pause_point_ready` and `turn_point_ready` are true from the PAUSE
and TURN zones on, so a zone skipped by a fix still triggers them.

## Side camera

The camera sits on its side on the back-right of the battery (decision 001).
`process_side_frame` turns each frame upright first (`SIDE_ROTATE` "ccw"),
so ahead is on the left, the near ground at the bottom and the floor beyond
the mat along the top; the frames everything after it sees are 240 × 320.
Recordings keep the webcam's own frames, so every recording replays the
same way. A part of the robot (a blue block today; its colour may change) and
a cable fill the bottom: `SIDE_SKIRT` (0, 210, 240, 110). On a straight the
band sees grass beyond the road edge.

`SIDE_BOX` (0, 150, 240, 40) is a band through the grass along the robot, just
above the skirt. Coming into a junction the cross road slides into it from
the left; past the cross road the far side's grass follows. Its road cut
(`side_v_cut`) is worked out on the band alone, because the webcam keeps its
own auto exposure and a cut over the whole view splits the white floor beyond
the mat from the grass (false road on the straights of 4 of the 6 new-mount
recordings). With a grass reference carried between frames, all six give one
ENTRY and one EXIT and nothing on the straights (decision 031).

| Job | How | Status |
| --- | --- | --- |
| Junction opening | The box's road fraction rising (ENTRY edge) | −0.258 m (P4b) |
| Far side of the cross road | Road fraction falling (EXIT edge) | +0.086 m (P4b) |
| Pivot point | `axle_line_x`: the crossing line's distance ahead of the rear axle, through `SIDE_GROUND_H` | Built (turn step 7): within 0.6 cm at tape spots; first read at +24-25 cm on the advance; assist (b) on, right turns (step 8) |
| Right-turn check | A RIGHT vote with no opening seen → stop | Dropped for the baseline; possible later option (decision 011) |

**The pivot point (`axle_line_x`, turn step 7, decision 034):** the cross
road's centre line shows as a column of dashes running up the view.
`color.mask_side_yellow` finds them: the yellow hue with saturation at least
`SIDE_YELLOW_S_MIN` (60; the near dashes are pale, S 75-100, under the front
camera's 110), and at least `SIDE_YELLOW_CONTRAST_V` brighter than the
darkest ground within `SIDE_YELLOW_HAT_PX` (a white top-hat), which drops
pale grass of the same hue whatever the exposure. Blobs whose ground centre
is `SIDE_AXLE_BAND_M` (0.20-0.70 m) out and whose length is a dash's
(`DASH_LEN_MIN_M`-`DASH_LEN_MAX_M`) are dashes. Other roads' lines are in
view further out, so every pair of dashes proposes a line and the one with
the most distinct dashes within `SIDE_LINE_FIT_TOL_M` wins (at least
`SIDE_LINE_MIN_DASHES`; blobs closer than a dash is long count once, so a
grass edge's specks don't make a line). The reading is the mean forward of
its dashes, not the line carried in to lateral 0: the ground fit bends
towards the right edge of the view, and carrying that tilt in missed the
tape by 1.2 cm. That takes the robot as square to the cross road (1° off is
about 8 mm); a line tilted more than `SIDE_LINE_MAX_TILT_DEG` (6°; approaches
are within 4°) is not read, which blanks it while the robot pivots. Checked
at tape spots (the robot placed by hand, square): +10, +5, 0, −5 cm read
+10.6, +4.8, −0.2, −5.2; the line is read from about +30 cm down to −6 cm
(behind that it leaves the view). On the six side recordings it reads only
at the junctions, 4-5 ms a frame.

**Measuring the edges:** place the robot by hand with its rear axle on tape
marks every 2.5 cm either side of each edge, read the band's road fraction
at each (side camera running, grass reference carried from mark to mark),
and take where it passes `SIDE_EDGE_FRAC`; repeat the two marks around each
edge from a fresh placement. A continuous push (`python -m tools.record
--side`, then `python -m tools.side_fixes RECORDING --tape START`) needs the
dash odometry, which stops counting past the junction centre, so it is good
for ENTRY only. While `SIDE_EDGES_M` is None the tool takes every edge it
finds.

## Run modes and the behaviour state machine

| Mode | What the robot does |
| --- | --- |
| DRIVE (start-up default, `START_MODE`) | Lane following; at each junction the location service places the robot, DECIDE acts on the voted sign: PAUSE, TURN or CROSS (turn service). Each zone is shown (the banner's zone strip) and printed, as in the quiz, with no judging pause; only Entering and Exiting are spoken, as "Entering" and "Exiting" (`DRIVE_SPOKEN_ZONES`, decisions 047, 052, 060) |
| QUIZ_INTERSECTION | Straight through every junction: APPROACH in READ_SIGN and PAUSE, CROSS from ENTERING to the end of EXITING, REACQUIRE, LANE_FOLLOW on to the next junction. A judging pause of `ZONE_PAUSE_S` at every zone change; each zone is shown, spoken and printed |
| QUIZ_SIGNS | Stays in IDLE with signs read all the time; shown and spoken |
| MANUAL_COURSE (Station 2, "Manual Course") | Stays in IDLE: START is ignored, the robot is driven by hand. No signs read, no location (decision 050). One of the owner's F1 recordings at a random moment every 8-15 s (decisions 054, 055) |
| LANE_CENTRE (Station 3, "Lane Centering") | DRIVE's path (`DRIVE_MODES`): lane following, APPROACH's hold, SEARCH, the recovery pivot and the end of the course as in DRIVE, but no signs read and DECIDE always CROSS (as for a STRAIGHT sign, whatever was read, an empty junction too). No judging pause. Each zone shown and printed but not spoken (`LANE_CENTRE_SPOKEN_ZONES`, none), what the robot does spoken, as in DRIVE, and an offset from the line: Correcting left / right, then Centred (decisions 050, 051, 053, 058) |
| DRIVE_PAUSED ("Drive with Pauses") | DRIVE (`DRIVE_MODES`, signs read and acted on as in DRIVE) with the intersection quiz's judging pause of `ZONE_PAUSE_S` at each zone change while moving, except a change met in TURN: on a turn it stops at Read the sign, Pause zone (that stop runs on into the advance; `TURN_ADVANCE_MAX_S` counts only driving) and Continue travel, on a straight pass at all six. At a PAUSE sign the Pause zone's stop runs inside STOP_HOLD. Every zone shown, spoken and printed, as in the quiz; what the robot does spoken as in DRIVE, without "Lane reacquired" (decision 057) |

Modes change only in IDLE; DRIVE, Sign Reading and the two station modes are
picked with the D-pad, Drive with Pauses with Square (decision 057), the
intersection quiz on the keyboards only (decision 050).
Signs are read through a whole intersection-quiz run and in QUIZ_SIGNS, never in
MANUAL_COURSE or LANE_CENTRE. In DRIVE (and DRIVE_PAUSED) they are read for the junction ahead: in
LANE_FOLLOW between passes and once a decided pass is past its junction (TURN
zone on), and in a pass not yet decided in LANE_FOLLOW and APPROACH until
DECIDE; SEARCH's hold reads them as LANE_FOLLOW does (decision 059), the
stopped search not at all; never through the junction itself (DECIDE to LANE_FOLLOW). The newest
voted sign (not NONE) is held for the next DECIDE, as the voter drops it once
the sign leaves the view, across a pass ending or being lost; DECIDE uses it
up, and a new run clears it (decisions 024, 038). Some signs leave the view
by about −1.17 m, soon after a pass starts (−1.30 to −1.34), so reading must
start before the pass.

**Lining up a one-junction run (Station 4).** After each run: STOP (R1), carry
the robot back, START. A new run keeps nothing of the last: STOP clears the
held sign, and START (IDLE → a moving state) resets the location tracker's
pass and `road_yaw` (a test checks). Where to put it, from what is recorded:

- *The pass:* the crossing line comes into view 1.29 m ahead, and a pass
  starts `LOCATION_START_FRAMES` (3) fixes later; driving onto it, passes
  start at −1.26 to −1.34 (decision 036). A run started closer than −1.29
  starts its pass at once, wherever it stands; one started closer than −0.66
  has no crossing line in view.
- *The sign:* reading starts with LANE_FOLLOW, not in IDLE. The voter needs
  `SIGN_VOTES_NEEDED` (3) readings in a row at `SIGN_HZ` (10), so at least
  0.2-0.3 s (6-9 cm at 0.235-0.288 m/s), and one NONE reading starts the count
  again. Some signs leave the view by about −1.17 m; 13 cm of reading before
  that (4-5 readings) once missed a sign (decision 038). One recorded sign read
  steadily from about −1.5 m.
- *So:* start with the rear axle at least 1.5 m before the junction centre
  (the robot's front at least 1.17 m before the cross road's centre line; the
  front is 0.33 m ahead of the axle). That gives about 33 cm (1.1-1.4 s, 11-14
  readings) before the earliest sign leaves the view, and the pass starts while
  driving, as on the course.
- *Not settled by the recordings:* how far back each of the four signs can
  still be read, and where each leaves the view. To measure: for each sign,
  START from −1.5, −1.8 and −2.1 m (rear axle, taped) in DRIVE with a recording
  (Triangle); in the loop log, the `sign` column shows the vote and the
  `zone` column's READ_SIGN start where it left the view (decision 038's sign
  cut). The farthest start that votes the right sign on every try is the upper
  limit.

| State | Steering | Speed | Leaves when → next |
| --- | --- | --- | --- |
| IDLE | none | 0 | START once `calib_gyro` = 3 (or after `IMU_CALIB_WAIT_S`, or with no IMU) → LANE_FOLLOW. Measures drift |
| LANE_FOLLOW | lane controller | `CRUISE_SPEED` | A pass reaches READ_SIGN → APPROACH (DRIVE and LANE_CENTRE: a pass first placed further on → APPROACH too, so DECIDE runs, but never a pass already decided: a turn hands back near s = 0, still in that pass; quiz: from ENTERING → CROSS). Lane lost for `LANE_LOST_TIMEOUT_S` with a fresh IMU and `road_yaw` → SEARCH, which drives on holding `road_yaw` (decision 059). `road_yaw` anchored |
| APPROACH | lane controller; once the fused lane conf drops below `LANE_CONF_WARN`, `hold_steer` on `road_yaw` until APPROACH ends, with no lane-lost stop meanwhile (a T-junction has no line beyond the cross road; needs a fresh IMU and `road_yaw`, decision 037) | `APPROACH_SPEED` | DRIVE and LANE_CENTRE: `pause_point_ready` → DECIDE. Quiz: ENTERING → CROSS. Pass lost → LANE_FOLLOW |
| DECIDE | — | — | Same step: `choose_action(the pass's held sign, stop_done)` → STOP_HOLD (PAUSE), TURN (LEFT, RIGHT, or UNKNOWN's fallback, `DEFAULT_ACTION`), CROSS (STRAIGHT, or a PAUSE served). LANE_CENTRE: always CROSS (decision 051) |
| STOP_HOLD | none | 0 | `STOP_HOLD_S` → DECIDE with the pause served. Measures drift |
| TURN | advance: `hold_steer`; pivot: `turn_steer` | advance: `APPROACH_SPEED`; pivot: `TURN_SPEED` (0) | Pivot settled → REACQUIRE, `road_yaw.after_turn` (Turn service) |
| CROSS | `hold_steer` on `road_yaw` | `CROSS_SPEED` | End of EXITING → REACQUIRE; `CROSS_TIMEOUT_S` of driving or pass lost → REACQUIRE |
| REACQUIRE | lane controller | `REACQUIRE_SPEED` | Completion-update rule → LANE_FOLLOW (Turn service). Lane lost for `LANE_LOST_TIMEOUT_S` with a fresh IMU and `road_yaw` → SEARCH, which drives on holding `road_yaw` (decision 059) |
| SEARCH | hold: `hold_steer` on `road_yaw`; then `turn_steer` to face `road_yaw` until `turn_done`; then none | hold: `APPROACH_SPEED`; then `TURN_SPEED` (0: a pivot in place); then 0 | Decisions 049, 059; three phases (`Behaviour.search_phase`): hold, pivot, wait. **Hold:** `SEARCH_HOLD_M`, timed at `APPROACH_SPEED` as the left turn's diagonal is (the learned speed, else `TURN_SPEED_FALLBACK_MPS_PER_UNIT`), or `SEARCH_HOLD_MAX_S` of driving if sooner, judging pauses not counted; the lane controller reset. A pass reaching READ_SIGN meanwhile → as LANE_FOLLOW would (APPROACH, whose own hold carries on, and DECIDE; never a pass already decided; quiz: its zone's state); the end mat seen → FINISHED; signs read as in LANE_FOLLOW. **Then** pivot and wait, with neither checked. The lane lined up (`lane_lined_up` at `REACQUIRE_CONF`) for `REACQUIRE_FRAMES` loops in a row, in any phase → LANE_FOLLOW, the lane controller reset (also when it came from REACQUIRE: no wrong-branch check after a search). `LANE_SEARCH_TIMEOUT_S` after the hold, judging pauses not counted → SAFE_STOP "lane lost". **Override on** (decision 059): the hold has no cap and never ends but by the above; switched on in the pivot or the wait, the hold starts again; switched off past the cap, the hold ends at once. IMU-steered: stops on a missing, invalid or stale IMU |
| SAFE_STOP | none | 0 | START → IDLE. The reason is shown |
| FINISHED | onto the mat: `hold_steer` on `road_yaw`; then none | onto the mat: `APPROACH_SPEED`; then 0 | From LANE_FOLLOW, APPROACH, CROSS, REACQUIRE or SEARCH's hold when the front camera sees the end mat (End of the course). Onto the mat → stopped `END_EXTRA_M` after the side camera reads it (after reading grass); `END_ONTO_MAT_MAX_S` of driving before it reads it → SAFE_STOP "end mat not reached". START → IDLE |

**Always:** STOP from any state → IDLE. Safety in moving states: motor serial
error; IMU missing or invalid ("IMU invalid") or stale ("IMU data stale") in the
IMU-steered states, TURN, CROSS, SEARCH and FINISHED while it drives onto the mat; lane lost for `LANE_LOST_TIMEOUT_S` in lane states:
SEARCH from LANE_FOLLOW and REACQUIRE with a fresh, valid IMU and `road_yaw`
anchored this run (decision 049), else SAFE_STOP "lane lost" (and always in
APPROACH, which holds `road_yaw` itself on a weak lane), the override on or
off. **Override** (decision 059): a toggle on PS5 Circle, the `o` key and the
screen's OVERRIDE button, obeyed in every state and mode and kept across runs,
off at start-up; while on, SEARCH's hold has no cap and SEARCH never stops
"lane lost". Every other stop is unchanged. **Recovery pivot:**
knocked more than `RECOVER_DEG` off `road_yaw` in a lane state, the robot pivots
back in place; SAFE_STOP after `RECOVER_TIMEOUT_S`. Decided once, in
`Behaviour.step` (`Behaviour.recovering`), and carried out by `drive_for_state`
(decision 012). SEARCH is the same: `Behaviour.step` enters it and moves its
phase on (`Behaviour.search_phase`: the hold's cap, then `turn_done`);
`drive_for_state` holds `road_yaw`, then pivots. The hold carries the robot
over a glare patch, worn tape or a dropped frame; a sideways push leaves it
parallel to the line, and then it is found only if the line is in the bands'
view once facing the road (about 0.17-0.38 m either side, by the geometry; to
confirm with the push test), as before the hold, about 2 s later. The recovery pivot, past `RECOVER_DEG`, comes first and keeps the lane
"seen" while it runs.

## End of the course

The course ends on a plain black mat (decision 041): road-coloured, with no
line and no grass, and the room's carpet beyond it. On the demo course it comes
about 1 m after the last junction; both runs that reached it in the demo room
(2026-12-10) saw it first in CROSS and went on in REACQUIRE. Lane following
can't be trusted there: the per-frame road cut splits the one-tone mat about in
half, the lane is built from false edges, and the mat's seam can start a false
junction pass. Unhandled, one run ended in SAFE_STOP "wrong branch" and the
other was stopped by hand.

**The front cue** (`color.end_mat_view`, `FrontResult.end_mat`): the far rows
(the `END_FAR_BANDS` = 2 farthest `FRONT_BANDS`, 1.10-1.29 m ahead) with at most
`END_GRASS_MAX_FRAC` grass, `END_YELLOW_MAX_FRAC` yellow and
`END_BRIGHT_MAX_FRAC` brighter than `ROAD_V_T_MAX` (decision 043). On the mat:
0.000 grass, at most 0.01% yellow, 0-8% bright. On the course: at least 0.10
grass (each recording's least 0.026-0.25). The brightness test rules out the
other views with no grass and no yellow: the carpet (42-48% bright, a left turn
at the mat's edge facing it), the test room's white floor and sun glare
(85-100%). The far rows, not all the lane rows: the mat fills them about 1.3 s
sooner, while the nearer rows still show the last mat's road, and the lane
follows false edges as soon as the mat reaches the nearer rows. In no recording
off the end mat do the two far bands look like it on 2 frames in a row; the
farthest band alone does on 6 (`quiz_intersection_20261115_223531`). Well onto
the mat the carpet beyond it comes into the far rows and the cue stops, long
after FINISHED began.

**Where it is looked for:** LANE_FOLLOW, APPROACH, CROSS, REACQUIRE and
SEARCH's hold (decision 059: from REACQUIRE after the last junction, 0.5 m of
hold reaches the mat), not while pivoting back to the road nor in the stopped
search. Never in TURN: a pivot near the mat's edge
faces the carpet. `END_FRONT_FRAMES` new front frames in a row → FINISHED,
whatever the state does meanwhile (the count carries from CROSS into
REACQUIRE). It runs after the safety checks, so it doesn't mask a motor or IMU
fault.

**FINISHED** has two phases (`Behaviour.finish_phase`):

1. **Onto the mat:** `hold_steer` on `road_yaw` at `APPROACH_SPEED`, as CROSS
   does, since the lane on the mat is false. The front cue comes with the mat's
   near edge about 1.0-1.1 m ahead of the rear axle; the robot drives on until
   the side camera's band reads road (`road_frac` ≥ `SIDE_ROAD_MIN_FRAC`) on
   `END_SIDE_FRAMES` new, fresh side frames in a row, counted only once the
   band has read grass (`road_frac` ≤ `SIDE_GRASS_MAX_FRAC`) since the cue.
   The band runs along the robot just ahead of the rear axle, and until then
   it sees the last mat's grass (0.00-0.12); on the mat it reads 0.66-1.00. A
   cue just after a turn comes with the junction's cross road still in the
   band, which reads as road too; the grass after it is what says the mat is
   next (decision 061). It then drives on for
   `END_EXTRA_M` (0.10 m), timed at `APPROACH_SPEED` as the left turn's
   diagonal is (the learned speed, else `TURN_SPEED_FALLBACK_MPS_PER_UNIT`).
   The side camera not reading the mat within `END_ONTO_MAT_MAX_S` of
   driving: SAFE_STOP "end mat not reached". With the IMU missing, invalid or
   stale: SAFE_STOP as in CROSS. With no road direction anchored this run, it
   stops at once.
2. **Stopped:** speed 0 until START or STOP (both → IDLE). Shown in green and
   spoken ("End of the course", `STATE_PHRASES`) on entry.

The end mat is about 1.5 m long (the user, 2026-12-13). The robot's front is
0.33 m ahead of the rear axle, so it leaves the mat with the axle 1.17 m past
the near edge. The side camera reads the mat with the axle a little past the
near edge; `END_EXTRA_M` on, the robot's front sits about 0.5-0.6 m onto the
mat. The cue fires with the near edge about 1.0-1.1 m ahead (at most 0.96 m if
it came a band late), so the side camera's reading comes after about 1.1-1.2 m
of driving (3.8-5.1 s at 0.235-0.288 m/s). `END_ONTO_MAT_MAX_S` (7.0 s) is at
most 2.02 m at the fastest speed measured on the mat (0.96 m/s per unit),
inside the 2.13 m from a cue 0.96 m short to the front leaving the mat, so the
robot stops on the mat even if the side camera never reads it.

## Turn service

Follows the Week 13 brief (`docs/course/RS_Week13_turn_service.pdf`) and
decisions 002 and 004-012. The **main controller** is `Behaviour.step` plus
`drive_for_state`: it chooses the action and, every loop, exactly one motion.
The turn service is the TURN state's handler with `control/turn_controller.py`:
it supplies a motion recommendation and a status.

### Success

| Property | Meaning here | How it is checked |
| --- | --- | --- |
| Correct direction | The robot takes the outgoing lane the sign asked for | IMU yaw within `TURN_HANDOFF_DEG` of the target at handoff, else "wrong branch" |
| Usable finish | Position and heading let lane following resume | REACQUIRE's lane checks pass for `REACQUIRE_FRAMES` in a row |
| Clear outcome | The controller knows when the turn is complete or can't finish | Every exit is LANE_FOLLOW or SAFE_STOP with a named reason |

### Contract

| | |
| --- | --- |
| **Receives** | The action (LEFT / RIGHT, from DECIDE); activation (entering TURN) and cancellation (STOP command, or any SAFE_STOP); each loop: IMU sample, `road_yaw`, `LocationObs` (s), front lane, time; limits from `config.py` |
| **Returns** | A `DriveCmd` for this loop (through `drive_for_state`), its phase (advance, pivot), done, or a failure reason |
| **Remembers** | Only this turn: direction, `yaw_target_deg` (`road_yaw` ± `TURN_ANGLE_DEG`, set on entry), phase and phase start time. Cleared on leaving TURN; a new turn starts fresh |

### Action-location cue

The location service supplies it: the sign is voted before the junction (in
DRIVE from past the last junction, decision 038); DECIDE
runs when `pause_point_ready` first holds (the PAUSE zone, s = −0.65); the
advance ends at s ≥ `TURN_PIVOT_S_M` (s = 0 is the junction centre at the rear
axle, decision 007; the offset corrects the estimate's error there, decision 018).

### Phases (baseline)

Right turns pivot in place at the centre. Left turns go in two stages so the
front's swing clears the sign at the far-left corner (decision 025): the
in-place pivot reaches 45 cm from the axle, and the sign stands 35 cm from the
centre. The left turn pivots to 60° about 3 cm later than decision 025's
point, with the rear axle 22 cm before the new road's line, and ends on that
line about 36 cm down the arm in the closed-loop sim (decisions 039, 040).
`turn_phase` is advance, then pivot (right) or pivot1, diagonal, pivot
(left); `turn_heading_deg` is the heading the phase holds or pivots to.

0. **Entry:** if `road_yaw` was never anchored this run, SAFE_STOP "no road
   direction". An old anchor is fine: `ROAD_YAW_STALE_S` (5 s) only raises the
   ROAD_YAW_STALE warning and never makes `road_yaw` invalid, so a PAUSE hold
   (3.5 s) plus the advance (up to 4 s) can't block the turn; drift is measured
   while stopped.
1. **Advance:** `hold_steer` on `road_yaw` at `APPROACH_SPEED` until s ≥
   `TURN_PIVOT_S_M` (−0.08 m, right) or `TURN_LEFT_PIVOT1_S_M` (−0.23 m,
   left: the axle about 22 cm before the new line, decision 040). Driven onto the junction, s reads about 8 cm
   short at the true centre (two left turns against a tape; 2-6 cm when pushed
   by hand, Location service, Accuracy), so the pivot starts 8 cm before s
   reaches 0 (decision 018). Capped by
   `TURN_ADVANCE_MAX_S` (4.0 s, start value: 0.65 m at the slower measured
   0.235 m/s plus a margin) of driving, counted from TURN entry (judging
   pauses not counted: Drive with Pauses' Pause-zone stop runs into it). With
   `TURN_SIDE_ASSIST_ENABLED` (assist (b), on) the advance ends on the side
   camera's line instead: `SIDE_AXLE_LINE_FRAMES` (2) new side
   frames in a row with `axle_line_x_m` at or below `SIDE_AXLE_LINE_TOL_M`
   (0.09 m, the lead: the robot travels about 6 cm after the trigger frame
   and the second frame lands up to 2 cm past the point; MEASURED, tape). A
   reading further than `SIDE_FIX_GATE_M` from where s puts the line (−s) is
   ignored. The left turn's pivot 1 starts at `TURN_LEFT_PIVOT1_LINE_M`
   (0.22 m) + `SIDE_LEFT_LINE_LEAD_M` (0.04 m, MEASURED: 19-20 cm on the tape at 0.20) the same way: the
   line is in view from about +27 cm, and s alone lands pivot 1 3 cm
   differently depending on whether the side ENTRY fix came first
   (decision 039). No line read this advance (no road on the right):
   s decides as above; a line read and then lost: s past the usual point by
   `SIDE_ASSIST_S_LATE_M` (0.06 m) ends it (decision 035). What ended it is
   printed ("TURN: pivot at s −0.07 (line +0.4 cm)", "s", "s, no line", "s,
   line lost").
2. **Left only, pivot 1 and the diagonal:** `turn_steer` to `road_yaw` +
   `TURN_LEFT_PIVOT1_DEG` (60°) until `turn_done` settles; then
   `hold_steer` on that heading at `APPROACH_SPEED` for
   `TURN_LEFT_DIAGONAL_M` (0.40 m: 20 cm over sin 30°, so from 22 cm the
   turn ends about 2 cm before the line, decision 040), timed from the learned speed
   (`LocationObs.speed_mps_per_unit`; the advance just taught it at the same
   speed) or `TURN_SPEED_FALLBACK_MPS_PER_UNIT` without a fresh one. The
   settled heading, the time and the speed's source are printed for each turn.
3. **Pivot:** `turn_steer(yaw, yaw_target_deg)` at `TURN_SPEED` (0) until
   `turn_done`: within `TURN_TOL_DEG` and turning slower than
   `TURN_SETTLE_MAX_DPS` for `TURN_SETTLE_FRAMES` (3, start value) loops in a
   row (decisions 017, 026). Steer is capped at `TURN_MAX_STEER` and is 0
   inside the band, so the pivot slows to a stop there. A pivot that stops
   outside the band (turning slower than `TURN_STALL_DPS`) gets at least
   `TURN_BREAKAWAY_STEER`, which starts it again from rest; once it turns,
   the floor is `TURN_MIN_STEER` again (decision 044). `TURN_TIMEOUT_S`
   counts from the start of each pivot only (decision 017). With
   `TURN_FRONT_ASSIST_ENABLED` (assist (a), off), the last pivot also ends once
   it is within `TURN_HANDOFF_DEG` of the target and the front lane is lined up
   (`lane_lined_up` at `TURN_HANDOFF_CONF`) for `TURN_SETTLE_FRAMES` loops in a
   row (decision 030).
4. **Finish:** `road_yaw.after_turn(direction)`, then REACQUIRE.

### Motor authority

`drive_for_state` selects one motion per loop.

| Condition | State(s) | Selected |
| --- | --- | --- |
| Normal lane travel | LANE_FOLLOW, APPROACH, REACQUIRE | Lane controller at `target_speed`, steer capped at `LANE_STEER_SPEED_RATIO` × speed |
| Knocked off the road | Lane states while the behaviour reports recovering | Pivot back on `road_yaw` |
| Lane lost, searching | SEARCH | Hold: `hold_steer` on `road_yaw` at `APPROACH_SPEED`; then `turn_steer` to `road_yaw` at `TURN_SPEED` until the behaviour ends the pivot; then speed 0, steer 0 (`Behaviour.search_phase`) |
| Active turn | TURN | Advance: `hold_steer`; pivot: `turn_steer` |
| Straight through | CROSS | `hold_steer` on `road_yaw` |
| End of the course, onto the mat | FINISHED (onto the mat) | `hold_steer` on `road_yaw` at `APPROACH_SPEED` |
| Turn complete, handoff met | REACQUIRE → LANE_FOLLOW | Lane following, under the completion-update rule |
| Stop, mode exit, judging pause, fault, end of the course | IDLE, DECIDE, STOP_HOLD, SAFE_STOP, FINISHED (stopped); `Behaviour.paused` | Speed 0, steer 0 |
| Driving by hand (approved exception) | IDLE, SAFE_STOP with the triggers held | `ManualControl` replaces the command in `control_step`. A STOP zeroes the motors and locks hand driving out until both triggers are released (`ManualControl.stop`) |

### Completion-update rule (decision 006)

REACQUIRE hands back to LANE_FOLLOW after `REACQUIRE_FRAMES` loops in a row with:

- fresh front lane conf ≥ `REACQUIRE_CONF`;
- |front heading error| < `TURN_HANDOFF_DEG`;
- IMU yaw within `TURN_HANDOFF_DEG` of the target: the turn's `yaw_target_deg`,
  or `road_yaw` after CROSS. Both are `road_yaw` as REACQUIRE sees it: it is
  not anchored in REACQUIRE, and after a turn `after_turn` has moved it to the
  turn's target.

The same loops with the lane checks met but the IMU check failed end in
"wrong branch". With the heading unusable (IMU missing, invalid or stale, or
`road_yaw` never anchored) neither count runs. The loop log's `reacquire_s`
holds REACQUIRE's driving time each loop, and its final value on the loop
that leaves it.

### Failure outcomes

| Situation | Handling | SAFE_STOP reason |
| --- | --- | --- |
| Heading data missing, invalid or stale in TURN or CROSS | Stop; never complete on that data. `vision_turn_steer` is not used (decision 019) | "IMU data stale"; "IMU invalid" for missing or `valid = False` |
| Heading data unusable in REACQUIRE | Handoff refused while it lasts; the REACQUIRE timeout ends it | "lane not reacquired" |
| No plausible outgoing lane | REACQUIRE for at most `REACQUIRE_TIMEOUT_S` of driving | "lane not reacquired"; no lane at all for `LANE_LOST_TIMEOUT_S`: SEARCH, then "lane lost" `LANE_SEARCH_TIMEOUT_S` after its hold (never with the override on; at once without a fresh IMU or `road_yaw`) |
| Lane locked but facing the wrong way | IMU check fails `REACQUIRE_FRAMES` in a row | "wrong branch" |
| Advance never reaches the pivot point | `TURN_ADVANCE_MAX_S` of driving from TURN entry (judging pauses not counted) | "advance did not reach the junction centre" |
| Pivot overshoots or stops progressing | `turn_steer` corrects in either direction within ±1, and restarts a pivot stopped outside the band at `TURN_BREAKAWAY_STEER` (decision 044); `TURN_TIMEOUT_S`, from the start of each pivot only | "turn timeout"; "first pivot timeout" for a left turn's pivot 1 |
| Left turn's diagonal timed implausibly long (speed too low) | Checked when it is timed, against `TURN_DIAGONAL_MAX_S` | "diagonal over its time limit" |
| Junction pass lost during the advance (s becomes None) | Stop | "junction position lost" |
| `road_yaw` never anchored this run, at TURN entry | Stop (an old anchor is fine: see Phases) | "no road direction" |
| STOP command | Cancel the turn → IDLE | — |

### Other sign actions under the same contract

| Action | Service behaviour | Controller responsibility |
| --- | --- | --- |
| PAUSE | STOP_HOLD: speed 0 for `STOP_HOLD_S` (drift measured meanwhile) | Activate at DECIDE (PAUSE zone); then DECIDE again with the pause served: CROSS |
| GO_STRAIGHT (`SignType.STRAIGHT`) | CROSS: `hold_steer` on `road_yaw` at `CROSS_SPEED` to the end of EXITING, then REACQUIRE (decision 005) | CROSS carries the robot through |
| UNKNOWN (`SignType.NONE` or no vote at DECIDE) | `DEFAULT_ACTION` (RIGHT): a right turn, as for a RIGHT sign | The owner's policy (decision 042) |

### Staged design (decision 002)

| Stage | What it adds | Flag (all default off) |
| --- | --- | --- |
| Baseline | IMU advance to s = 0, IMU pivot, handoff rule, failures | — |
| Assist (a): front-camera handoff | The last pivot may finish within `TURN_HANDOFF_DEG` once the front lane is lined up at conf ≥ `TURN_HANDOFF_CONF` for `TURN_SETTLE_FRAMES` loops (decision 030); built | `TURN_FRONT_ASSIST_ENABLED` |
| Assist (b): side-camera pivot point | The advance ends when `axle_line_x_m` reaches `SIDE_AXLE_LINE_TOL_M` (right, 0.09 m lead) or `TURN_LEFT_PIVOT1_LINE_M` + `SIDE_LEFT_LINE_LEAD_M` (left's pivot 1), 2 frames in a row, gated on s; s stays the fallback (decisions 035, 039); built, on: right turns stop 0-2 cm past the line (tape, 2026-12-09) | `TURN_SIDE_ASSIST_ENABLED` |

Each assist is turned on only when the trials show the baseline needs it.

### Test and evidence plan

| Course trial | Evidence | Where it runs |
| --- | --- | --- |
| Repeated left and right turns | Correct lane, usable finish (lateral and heading at the handoff, from the loop log), continuation to the next junction | Unit tests with scripted IMU, lane and location sequences check the logic; the evidence itself needs the course (loop log plus a recording per run) |
| Pivot position | Where the rear axle really stops before the pivot, against a tape, left and right; sets `TURN_PIVOT_S_M` | Course |
| Assist (b) against the baseline | The same tape measurement with `TURN_SIDE_ASSIST_ENABLED` on and off; the printed trigger and the loop log's `axle_line_x_m` against s; sets `SIDE_AXLE_LINE_TOL_M`. Done 2026-12-09 for right turns: at a lead of 0 the axle stopped 8.0 / 8.5 cm past the line, at 0.08 m 1-2 cm past (baseline: 0-1.3 cm before the centre); the line read 1.5-7 cm from −s, inside the 10 cm gate. Left turns' pivot 1 at 20 cm + 4 cm lead: 19-20 cm on the tape (2026-12-10, decision 039) | Course |
| Different approach positions and headings | The recovery range and its limits: start offsets of 0, ±3, ±6 cm and ±5°, ±10° | Scripted tests for the target and handoff logic; the range itself on the course |
| Missing or ambiguous observations | The expected fault, never a false completion: IMU missing / stale, front camera covered after the pivot, wrong branch, location lost | Scripted tests for each fault; on the stand (wheels off the ground) for IMU and camera dropouts |

Every course run starts on a straight far enough before the first junction for
the lane to lock and `road_yaw` to anchor (the DIAGNOSTIC view shows it) before
the sign is read; a run that never anchors ends its first turn in "no road
direction". Trials run in room light and in daylight.

Replay (`tools/replay.py`) runs perception and lane control but not behaviour, so
turn evidence comes from scripted tests and course runs. Each course trial is
recorded (REC) so perception can be replayed afterwards; the pivot position is
checked against a tape.

## Turn implementation plan

Each step is one PR with its tests. Names marked (proposed) are agreed in the
step.

**Before the turn steps:**

| | Step | Files | Done when |
| --- | --- | --- | --- |
| P1 | Cleanup: dead code and duplicates (decisions 013, 015) | approved list | Tests pass; old loop logs and recordings still load (replay, `steer_report` latency) |
| P2 | Adaptive road cut back (decisions 014, 021, 022, 023) | `config.py`, `tools/tune_colors.py`, `tools/compare_cuts.py`, `perception/color.py` | Lane, flare and seam results hold with a real clamp gap on the test-room recordings, new room-light recordings and `test/data/seam/`; 146 removed |
| P2b | Colour lock under changing daylight (decisions 021, 027) | `hal/exposure.py`, `hal/camera.py`, `loop_log.py`, `run_recorder.py`, `tools/tune_colors.py` (`--check`), `tools/menu.py`, `config.py` | Each lock's values logged (start-up, loop log, `meta.json`); the colour check fails on the 2026-12-08 runs that missed their sign and passes the runs that worked. Later, from logged locks in room light and daylight: fixed colour gains, if the check fails often. `ROAD_S_MAX` widened in P2c |
| P2c | Road clamp and road saturation rechecked in daylight (decisions 022, 023, 028) | `config.py` (`ROAD_V_T_MIN`, `ROAD_V_T_MAX`, `ROAD_S_MAX`, `SIDE_ROAD_S_MAX`, `COLOUR_CHECK_REJECT_MAX`), `perception/color.py` | `tools.compare_cuts` and `tools.tune_colors --survey` on the daylight recordings: the clamp holds (only sun glare goes above 170); `ROAD_S_MAX` swept on every December recording and split per camera, front 110; the numbers in `config.py` and decision 028 |
| P3 | STOP on R1 and the display's `s` key, Cross and Space START only; STOP locks out hand driving; recovery decided once in `step` (decisions 012, 016) | `config.PS5_BUTTONS`, `ui/gamepad.py`, `ui/screen.py`, `main.py` help text, `control/manual.py`, `behavior/state_machine.py`, `control/command.py` | `test_operator`, `test_record_manual`, `test_state_machine` cover each |
| P4 | Side camera for the new mount (decisions 029, 031) | `perception/side_surface.py`, `perception/color.py`, `robot_types.SideResult`, `config.py`, `main.py`, `ui/screen.py`, `tools/replay_screen.py`, `tools/side_fixes.py`, `test_side.py` | Frames turned upright in side perception; `SIDE_SKIRT`; `SIDE_BOX` in the grass; the band's own cut with a grass reference (`side_v_cut`) instead of the clamped whole-view Otsu; edges None (side fixes off, said at start); new-mount test frames; `SIDE_ROAD_S_MAX` checked (road S at most 69); one ENTRY and one EXIT on each of the six new-mount recordings |
| P4b | Side edges and the pivot point measured on the new mount (decision 029) | `config.py` (`SIDE_EDGES_M`, then `TURN_PIVOT_S_M`) | Edges from placements on tape marks, repeated within 2 cm (ENTRY −0.258, 0.2 cm apart; EXIT +0.086, the last two of three 0.4 cm apart); then `TURN_PIVOT_S_M` rechecked on the mat with the side fixes on: after a right turn the lane's lateral error at the handoff is the pivot's distance from the centre (0.0 / 1.3 cm before it; −0.08 stays) |

**Turn steps:**

1. **DECIDE and STOP_HOLD.**
   - Files: `behavior/state_machine.py` (`step` passes the location in DRIVE;
     `_on_approach` → DECIDE on `pause_point_ready`; `_on_decide`;
     `_on_stop_hold`; `_handler`), `control/command.py`.
   - Types/config: none new. DECIDE resolves in the same step, so there is no
     stopped loop between APPROACH and TURN or CROSS (decision 020). LEFT and
     RIGHT go to SAFE_STOP "turn not built" until step 2.
   - Tests: DRIVE with scripted locations: STRAIGHT → CROSS, PAUSE →
     STOP_HOLD for `STOP_HOLD_S` → CROSS, NONE → `DEFAULT_ACTION` (RIGHT since decision 042); the quiz is
     unchanged.
   - Done when: the closed-loop junction test (`test_intersection_quiz.py`
     style) passes in DRIVE for STRAIGHT and PAUSE.
2. **TURN baseline.**
   - Files: `behavior/state_machine.py` (`_enter(TURN)` sets direction,
     `yaw_target_deg`, phase; `_on_turn`), `control/command.py` (TURN branch),
     `control/turn_controller.py` (`turn_done` settling).
   - Config: `TURN_ADVANCE_MAX_S` = 4.0, `TURN_SETTLE_FRAMES` = 3 (start
     values), `TURN_PIVOT_S_M` = 0.0 **(proposed, start value)**;
     `ADVANCE_AFTER_LINE_S` removed.
   - Tests: left and right with scripted IMU yaw: advance until s ≥
     `TURN_PIVOT_S_M`, pivot to `road_yaw` ± 90° and settle, `after_turn`,
     REACQUIRE; each phase's `DriveCmd`.
   - Done when: tests pass; on the stand the robot pivots ±90° by the IMU; one
     left and one right on the course with loop logs, the axle's stop measured
     against a tape.
3. **Fault outcomes and timeouts.**
   - Files: `behavior/state_machine.py` (`_check_safety`, `_on_turn`).
   - Config: `TURN_TIMEOUT_S` used, counted from the pivot start; reasons per
     the failure table ("IMU invalid", "no road direction", "junction position
     lost", "turn timeout", "advance did not reach the junction centre").
   - Tests: one per row of the failure table; no false completion.
   - Done when: every failure row has a passing test (BUILD_STATUS row 4
     closed).
4. **REACQUIRE handoff rule.**
   - Files: `behavior/state_machine._on_reacquire`, `loop_log.py`.
   - Config: `REACQUIRE_TIMEOUT_S` = 5.0 (start value); `TURN_HANDOFF_DEG`
     reused. Loop-log column for REACQUIRE duration, `reacquire_s`.
   - Tests: handoff after turn and after CROSS; wrong branch after
     `REACQUIRE_FRAMES`; timeout in DRIVE and in the quiz; pauses not counted.
   - Done when: tests pass; the course trials' loop logs show REACQUIRE times.
5. **Assist (a).**
   - Files: `control/turn_controller.py` (`front_assist_done`, `lane_lined_up`), `behavior/state_machine.py`.
   - Config: `TURN_FRONT_ASSIST_ENABLED` = False.
   - Tests: off = baseline; on = finishes within `TURN_HANDOFF_DEG` with a
     confident front lane.
   - Done when: course trials compare baseline and (a).
6. **Side-camera ground calibration** (decision 033). Needs P4.
   - Files: `tools/calibrate.py` (`side capture`, `side fit`),
     `tools/side_calib_ui.py` (guided screen), `tools/calib_ui.py` (hooks),
     `tools/menu.py` (SIDE CALIB tile), `config.py`.
   - Config: `SIDE_GROUND_H`, `CALIB_SIDE_POSITIONS`,
     `CALIB_SIDE_HOLDOUT_TOL_M` = 0.01 m. The fit counts forward from the
     rear axle itself, so the camera's own position isn't needed.
   - Tests: synthetic board images from a virtual side camera, as for the
     front fit.
   - Done when: the held-out board spot reads within 1 cm (mean corner
     error), see Side camera calibration.
7. **`axle_line_x`.**
   - Files: `perception/side_surface.py`, `robot_types.SideResult`.
   - Files: `perception/color.py` (`mask_side_yellow`), `config.py`.
   - Types: `SideResult.axle_line_x_m`.
   - Config: `SIDE_YELLOW_S_MIN`, `SIDE_YELLOW_HAT_PX`,
     `SIDE_YELLOW_CONTRAST_V`, `SIDE_AXLE_BAND_M`, `SIDE_LINE_FIT_TOL_M`,
     `SIDE_LINE_MIN_DASHES`, `SIDE_LINE_MAX_TILT_DEG` (decision 034).
   - Tests: side frames at tape spots (+10, +5, 0, −5 cm; −10 is out of
     view), real junction frames, synthetic lines.
   - Done when: within 1 cm of the tape at every spot the line is in view
     (done: 0.6 cm worst, see Side camera).
8. **Assist (b).**
   - Files: `behavior/state_machine.py` (`_turn_advance`, `_advance_end`,
     `_line_reached`), `main.py` (the side result to the behaviour and the
     log), `loop_log.py` (`axle_line_x_m`).
   - Config: `TURN_SIDE_ASSIST_ENABLED` = True, `SIDE_AXLE_LINE_TOL_M` =
     0.09 m (MEASURED), `SIDE_AXLE_LINE_FRAMES` = 2, `SIDE_ASSIST_S_LATE_M` =
     0.06 m (decision 035).
   - Tests: off = baseline; on = pivot starts on the side line (2 new frames,
     a repeat doesn't count); the lead moves the point; the left turn's pivot 1 on the line
     (decision 039); a line far from s, a stale frame or no side camera → s; a line
     lost → s + `SIDE_ASSIST_S_LATE_M`.
   - Done when: course trials compare the pivot position with the baseline's
     2-6 cm (done 2026-12-09, right turns: 1-2 cm past the line at a lead of
     0.08 m, against a tape; see the evidence plan).

## Display and operator controls

The 800 × 480 screen has a main area with a run-mode banner (the zone strip
during a pass, else the voted sign; REC and the time while recording) and a
control column: START, REC, STOP (not an emergency stop), a warning light,
OVERRIDE (a toggle, filled amber while on, and OVERRIDE on the banner after the
mode; decision 059), VIEW.
Views cycle DRIVE (lane gauge, steer bar, pre-flight list, strip chart) →
CAMERA (front view with annotations, side inset, sign panel) → DIAGNOSTIC (every
number, with a QUIZ section).

**Zone strip** (decision 052): during a pass the banner's right side shows the
pass's six zones, Read, Pause, Enter, Turn, Exit, Cont. (`ZONE_STRIP_LABELS`):
the current one filled yellow, the passed ones green with a tick, the rest
muted; before READ_SIGN (CONTINUE at s < 0) none is current or passed. The
state comes from the current zone alone, as zones only move forward, so a
zone shown too briefly to read (PAUSE: median 0.33 s in the December DRIVE
logs, down to one 0.1 s frame at `UI_HZ`) or never shown (a loop stall of
1.7-2 s skipped one twice; a pass that starts late) is still ticked once
passed. `ui/panels.draw_zone_strip` draws it; replay draws the same at the
top of its telemetry panel, from the loop log's zone and s.

**CAMERA view, the behaviour box** (decision 048): top-left on the front
image, on a darkened box sized to its text, first line 14 view px (26 px on
the screen), then 11 (20 px). It is drawn first, so the sign box and label, the
lane fit and the centreline are drawn over it and never hidden.
`ui/panels.behaviour_lines` builds the text, `ui/overlay.draw_behaviour` draws
it; replay (`tools/replay_screen.py`) draws the same from its loop log row.

| State | First line | Then |
| --- | --- | --- |
| TURN | TURN LEFT / RIGHT · advance, pivot 1, diagonal or pivot | zone, s |
| STOP_HOLD | PAUSE and the seconds left of `STOP_HOLD_S` | zone, s |
| CROSS, REACQUIRE | CROSS · straight on; REACQUIRE · finding the lane | zone, s |
| the recovery pivot | RECOVERING TO CENTRE | |
| SEARCH | HOLDING HEADING during the hold, then SEARCHING (amber; the header shows SEARCH in amber; decision 059) | |
| SAFE_STOP | SAFE STOP | the reason |
| FINISHED | END MAT · driving onto it (amber border round the image); FINISHED · end of the course (green border) | |
| others | the state | zone, s in a pass |

Replay has what the loop log records: state (and since when, for the
countdown), stop reason, zone and s; the turn's direction and phase, the
recovery pivot and the finish phase are on the robot's screen only.

| Control | PS5 | Display keyboard | Terminal (main.py) |
| --- | --- | --- | --- |
| START (IDLE; SAFE_STOP and FINISHED → IDLE; ignored elsewhere) | Cross | Space | Enter |
| STOP (any state; also locks out hand driving until both triggers are released) | R1 | `s`; STOP button on screen | `s` + Enter |
| RECORD and START; again: STOP | Triangle | `r` | `r` + Enter |
| Mode (IDLE only): Drive (Stations 4 and 5) | D-pad Right | 1 | 1 + Enter |
| Mode: Intersection quiz | — | 2 | 2 + Enter |
| Mode: Sign Reading | D-pad Down | 3 | 3 + Enter |
| Mode: Manual Course (Station 2) | D-pad Left | 4 | 4 + Enter |
| Mode: Lane Centering (Station 3) | D-pad Up | 5 | 5 + Enter |
| Mode: Drive with Pauses | Square | 6 | 6 + Enter |
| Override on / off (any state; decision 059) | Circle | `o`; OVERRIDE button on screen | `o` + Enter |
| Next view | Options | `v` | — |
| Drive by hand (IDLE, SAFE_STOP) | R2 throttle, L2 reverse, left stick steer | — | — |

A screen STOP is a convenience, not an emergency stop: a physical switch on
motor power is still needed, and the Sabertooth serial timeout covers a crashed
program. A held button counts once (`Gamepad` waits for the release).

Spoken: each zone change during a pass (`ZONE_PHRASES`; in DRIVE only
`DRIVE_SPOKEN_ZONES`, Entering and Exiting, decision 052, in its own words, "Entering" and "Exiting" without "intersection", decision 060; in LANE_CENTRE none, `LANE_CENTRE_SPOKEN_ZONES`, decision 058; Drive with Pauses speaks every zone), each newly voted sign (`SIGN_PHRASES`) and what the robot
does (`STATE_PHRASES`, `STOP_REASON_PHRASES`; decision 045):

| Change | Spoken | Key |
| --- | --- | --- |
| → STOP_HOLD | Pausing | `STOP_HOLD` |
| → TURN | Turning left / Turning right (`UiPacket.turn_direction`) | `TURN_LEFT`, `TURN_RIGHT` |
| → CROSS (STRAIGHT, as it drives on) | Going straight | `CROSS` |
| STOP_HOLD → CROSS | Continuing | `CROSS_FROM_STOP_HOLD` |
| TURN → REACQUIRE | Turn complete | `REACQUIRE_FROM_TURN` |
| REACQUIRE → LANE_FOLLOW (not in DRIVE or DRIVE_PAUSED: `DRIVE_SILENT_STATES`, decisions 056, 057) | Lane reacquired | `LANE_FOLLOW_FROM_REACQUIRE` |
| the recovery pivot starts (`UiPacket.recovering`) | Recovering to centre | `RECOVERING` |
| → SEARCH (the hold starts; again if the override restarts it) | Lane lost, holding heading | `SEARCH` |
| SEARCH's hold ends without the lane | Searching for the lane | `SEARCH_PIVOT` |
| SEARCH → LANE_FOLLOW | Lane found | `LANE_FOLLOW_FROM_SEARCH` |
| LANE_CENTRE only: the lane lateral past `OFF_CENTRE_M` for `OFF_CENTRE_S` | Correcting left (right of the line) / Correcting right (left of it): the way it steers back | `CORRECTING_LEFT`, `CORRECTING_RIGHT` |
| LANE_CENTRE only: then back within `CENTRED_M` for `CENTRED_S` | Centred | `CENTRED` |
| the override switched (every mode) | Override on / Override off | `OVERRIDE_ON`, `OVERRIDE_OFF` |
| → SAFE_STOP | "Safe stop, " and the reason, else "Safe stop" | `STOP_REASON_PHRASES`, `SAFE_STOP` |
| → FINISHED | End of the course | `FINISHED` |

**F1 sounds** (Station 2, decisions 054, 055): while Manual Course is selected
and the robot is in IDLE, one of the owner's F1 recordings plays at a random
moment `F1_INTERVAL_S` (8-15 s) after the last one started, or after the mode
was picked, never the same twice in a row. They are 16-bit PCM WAVs in
`AUDIO_DIR/F1_DIR`, named in `F1_FILES` (today five: an engine fly-by, gear
upshifts, a wheel gun, "Box box" and the start lights, 1.1-4.8 s); nothing is
generated. One missing or unreadable (an MP3 renamed, say) is left out, with a
message at start-up. `AUDIO_DIR` is git-ignored, so they live on the robot
only. They play through the announcer's player at `F1_VOLUME` (the phrases'
volume is set back straight after), only when no phrase is playing or waiting;
a phrase that comes during one waits for its end. A mode change cuts a sound
that is playing.

The offset phrases (decision 053) are worked out in the announcer from each
packet's fused lane lateral, in LANE_FOLLOW outside a junction pass and not
during the recovery pivot (SEARCH is another state); anywhere else the check
starts again, silent. The gap between the two limits (2.5-5 cm) and the hold
times keep it from repeating at either limit, and one-frame lane glitches
(up to 0.23 s on the recorded straights) from speaking at all. Simulated
offset starts: 10 and 15 cm say Correcting 0.3 s after START and Centred 0.5 s
after the lateral is back within 2.5 cm (about 2.9 and 4.1 s in); a 5 cm start
peaks at 5.0 cm and says neither.

A state change speaks the most specific key with a phrase (direction, then
`<state>_FROM_<last state>`, then the state), so LANE_FOLLOW at a run's start
and REACQUIRE after CROSS are silent. These are spoken in DRIVE, LANE_CENTRE and
DRIVE_PAUSED only (`DRIVE_MODES`, decisions 051, 057), except SAFE_STOP and FINISHED (every mode):
the intersection quiz speaks its zones as before. Every SAFE_STOP reason in `behavior/state_machine.py` has a
`STOP_REASON_PHRASES` entry (a test checks). The display passes every packet
to the announcer, so a short state (REACQUIRE, from 0.17 s) is never missed.

One phrase at a time. What the robot does is never dropped and plays before
any waiting zone or sign; of zones and signs at most one waits per kind, and a
newer one replaces it. The quiz's judging pause leaves time for each zone's
phrase. DRIVE has none, and speaks only Entering and Exiting, so neither is
replaced: on a straight pass at 0.3, simulated with the robot's WAVs, "Going
straight" starts with CROSS, Entering about 1.0 s into its 1.5 s zone and
Exiting about 0.8 s into its 1.0 s zone (decision 052, timed with the longer
"... intersection" phrases; DRIVE's "Entering" and "Exiting" end sooner, 060); the lane coming back is silent in DRIVE (decision 056).
LANE_CENTRE speaks no zone (decision 058): only what the robot does, its
offset from the line and the end of the course.

## Configuration variables

Every tunable lives once, in `config.py`. MEASURED values come from the robot
or the course; start values are marked; `None` means not measured.

### Timing and cameras

| Variable | Value | Used by |
| --- | --- | --- |
| `CONTROL_HZ`, `IMU_HZ`, `CAM_FPS` | 30, 50, 30 | loop, IMU, cameras |
| `MAX_OBS_AGE_S`, `LANE_LOST_TIMEOUT_S` | 0.15, 0.5 s | freshness, safety |
| `FRONT_SIZE`, `FRONT_LANE_SIZE` | (640, 480), (320, 240) | front camera |
| `FRONT_LENS_POSITION` | 2.0 dioptres (MEASURED) | `CsiSource` |
| `FRONT_BANDS` | 7 bands (y_top, y_bottom, forward_m, half_road_px, m_per_px), MEASURED 2026-11-15 | front lane, location |
| `FRONT_GROUND_H`, `FRONT_CAM_MATRIX`, `FRONT_DIST_COEFFS` | MEASURED; lens values optional (None) | calibration check |
| `ROAD_WIDTH_M` | 0.305 m (MEASURED) | bands |
| `SIDE_CAM_DEVICE`, `SIDE_CAM_FOURCC` | by-id path, "MJPG" (YUYV gives 3 fps) | `UsbSource` |
| `SIDE_SIZE`, `SIDE_CAPTURE_SIZE` | (320, 240) as the webcam gives it (240 × 320 upright), (1024, 768) (whole sensor, 18.5 fps) | `UsbSource` |
| `SIDE_ROTATE`, `SIDE_SKIRT` | "ccw"; (0, 210, 240, 110) in upright px | `upright`, `make_side_masks` |
| `SIDE_GROUND_H` | MEASURED (`calibrate side fit`): upright side px → (forward_m, lateral_m) from the rear axle; None until fitted | `axle_line_x` |
| `SIDE_CAM_ENABLED`, `SIDE_CAM_FPS_MIN` | True, 15 fps | `main`, health |
| `MIN_LINE_PX`, `LINE_WINDOW_PX`, `ROAD_COL_FRAC`, `ROAD_GAP_MAX_PX`, `ROAD_LINE_GAP_PX`, `FRONT_FIT_RMS_MAX_M` | 30, 10, 0.5, 8, 25, 0.03 | front lane |
| `LANE_SEARCH_M`, `LANE_SEARCH_MAX_AGE_S`, `LANE_SEARCH_MIN_CONF` | 0.06 m, 0.2 s, 0.5 | `LaneTracker` |
| `LANE_OUTLIER_M`, `LANE_MIN_KEEP`, `LANE_EDGE_WEIGHT` | 0.015 m, 3, 0.5 | `fit_robust` |

### Exposure and colour tests (OpenCV HSV: H 0-179)

| Variable | Value | Used by |
| --- | --- | --- |
| `EXPOSURE_MODE`, `CAM_WARMUP_S`, `EXPOSURE_MAX_US` | 'locked', 2.0 s, 10000 µs | `ExposureControl` |
| `EXPOSURE_TARGET_V`, `EXPOSURE_STEP`, `EXPOSURE_CHECK_FRAMES`, `EXPOSURE_MIN_US`, `EXPOSURE_TOL_V`, `EXPOSURE_GAIN_MIN`/`MAX` | None, 0.1, 15, 100, 10, 1-8 | managed mode |
| `USB_AUTO_EXPOSURE_AUTO`/`MANUAL`, `USB_EXPOSURE_UNIT_US`, `USB_LOCK_EXPOSURE_US`, `USB_LOCK_GAIN` | 3 / 1, 100, None, None (CONFIRM on the bench) | `UsbSource` |
| `DARK_WARN_V`, `BRIGHT_WARN_V` | 40, 220 | health |
| `YELLOW_H_MIN`/`MAX`, `YELLOW_S_MIN`, `YELLOW_V_MIN` | 18/31, 110, 70 (MEASURED, test lighting) | `mask_yellow` |
| `ROAD_S_MAX`, `SIDE_ROAD_S_MAX`, `ROAD_V_T_MIN`, `ROAD_V_T_MAX` | 110 (front, TUNED by a sweep of the December recordings, decision 028), 90 (side; checked on the new mount in P4: road S at most 69), 60, 170 (limits from the Otsu survey of the test-room recordings, raw Otsu 64-192, and rechecked on the daylight recordings, where only sun glare goes above 170; top held at 170 by the side camera's synthetic test frames) | `mask_road` |
| `COLOUR_CHECK_FRAMES`, `COLOUR_CHECK_REJECT_MAX` | 30, 0.3 (start value at `ROAD_S_MAX` 110: normal locks 0-13%, the bluest locks seen 38-73%) | `tools/tune_colors.py --check` |
| `ROAD_GREEN_H_MIN`/`MAX`, `ROAD_GREEN_S_MIN` | 35/75, 30 (MEASURED) | `mask_road` (front) |
| `DASH_LAB_B_MIN` | 145 (MEASURED) | `mask_dash` |
| `WHITE_S_MAX`, `WHITE_V_REL`, `WHITE_V_PCT` | 50, 0.8, 95 | `mask_white` |
| `RED_H_LOW_MAX`, `RED_H_HIGH_MIN`, `RED_S_MIN` | 3, 170, 121 (TUNED) | `mask_red` |

### Junction cues and location

| Variable | Value | Used by |
| --- | --- | --- |
| `CROSS_LINE_MIN_FRAC`, `CROSS_ROAD_EXTRA_M`, `CROSS_ROAD_CHECK_PX`, `CROSS_ROAD_CLOSE_PX`, `CROSS_LINE_CLOSE_PX`, `CROSS_LINE_TILT_PX`, `CROSS_LINE_ROAD_PX` | 0.3, 0.15 m, 10, 11 (TUNED), 61, 4, 7 | `crossing_line_row` |
| `FLARE_STRIP_PX`, `FLARE_CLOSE_PX`, `FLARE_MIN_M`, `FLARE_WIDE_STRIPS`, `FLARE_NORMAL_STRIPS`, `FLARE_BASE_MAX_M`, `FLARE_BASE_MIN_M` | 4, 7, 0.10 m, 3, 3, 0.09 m, −0.09 m | `road_widening`, `flare_row` |
| `DASH_WINDOW_M`, `DASH_GAP_ROWS`, `DASH_LEN_MIN_M`/`MAX_M`, `DASH_MAX_STEP_M`, `DASH_MAX_BACK_M`, `DASH_MATCH_TOL_M`, `DASH_MIN_MATCHES` | 0.02, 1, 0.015/0.08, 0.05, 0.01, 0.012, 2 | dash odometry (dash spacing 0.115 m, MEASURED) |
| `FLARE_TO_CENTRE_M` | 0.18 m (MEASURED on junction_1-3) | `camera_fix` |
| `READ_SIGN_LATEST_M`, `ZONE_BOUNDS_M`, `ZONE_REF_X_M` | −0.93; (−0.93, −0.65, −0.55, −0.10, 0.05, 0.35); 0 (MEASURED with a tape) | zones |
| `SIGN_CUT_EDGE_PX`, `SIGN_CUT_READINGS` | 8, 2 | READ_SIGN from the sign leaving view |
| `LOCATION_START_FRAMES`, `LOCATION_PASS_END_M`, `LOCATION_DR_CONF_M`, `LOCATION_SPEED_FRAMES`, `LOCATION_SPEED_MIN_CMD`, `LOCATION_BACK_MAX_M`, `LOCATION_HISTORY_FRAMES`, `LOCATION_SPEED_STALE_S` | 3, 1.0 m, 0.5 m, 30, 0.05, 0.1 m, 30, 5.0 s | `LocationTracker` |
| `ZONE_PAUSE_S` | 2.0 s | judging pause (quiz; Drive with Pauses outside TURN) |
| `JUNCTION_CORNER_M` | 0.28 m (course diagram) | reference: the tests' synthetic junction; the robot reads none |
| `SIDE_BOX` | (0, 150, 240, 40) in upright px (P4, decision 031) | `classify_surface`, `side_v_cut` |
| `SIDE_TWO_TONE_GAP_V`, `SIDE_GRASS_REL` | 70, 0.75 (TUNED on the six new-mount recordings) | `side_v_cut` |
| `SIDE_ROAD_MIN_FRAC`, `SIDE_GRASS_MAX_FRAC`, `SIDE_EDGE_FRAC` | 0.6, 0.2, 0.5 | side box classes, edges |
| `SIDE_EDGES_M`, `SIDE_FIX_GATE_M` | ENTRY −0.258, EXIT +0.086 (MEASURED, P4b); 0.10 m | side fixes |
| `SIDE_FIXES_ENABLED`, `SIDE_EDGE_MAX_GAP_S`, `SIDE_CHECK_OK_CM` | True (an edge that is None is still off), 0.1 s, 3.0 cm | side fixes, display |
| `SIDE_TAPE_STEP_M`, `SIDE_TAPE_STILL_M`, `SIDE_TAPE_HOLD_S` | 0.10, 0.005 m, 1.5 s | `tools/side_fixes.py --tape` |
| `SIDE_YELLOW_S_MIN`, `SIDE_YELLOW_HAT_PX`, `SIDE_YELLOW_CONTRAST_V` | 60, 31 px, 60 (TUNED on the side recordings) | `mask_side_yellow` |
| `SIDE_AXLE_BAND_M`, `SIDE_LINE_FIT_TOL_M`, `SIDE_LINE_MIN_DASHES`, `SIDE_LINE_MAX_TILT_DEG`, `SIDE_LINE_COLOUR` | (0.20, 0.70) m, 0.02 m, 3, 6°, yellow | `axle_line_x` (decision 034) |

### Signs

| Variable | Value | Used by |
| --- | --- | --- |
| `SIGN_HZ` | 10 Hz | `SignPacer` |
| `SIGN_ROI` | (0, 0, 176, 240) lane px | `sign_roi` |
| `SIGN_LINE_KERNEL_PX`, `SIGN_LINE_CONTRAST`, `SIGN_LINE_DILATE_PX` | 13, 25, 3 | `mask_dark_lines` |
| `SIGN_MIN_AREA_PX`, `SIGN_ASPECT_MIN`/`MAX`, `SIGN_FILL_MIN`, `SIGN_INK_MAX`, `SIGN_EDGE_PX`, `SIGN_BBOX_PAD_FRAC` | 1600, 1.1/1.7, 0.85, 0.4, 2, 0.08 | candidates |
| `SIGN_RED_MIN_FRAC` | 0.15 | `red_check` |
| `SIGN_CROP_PX`, `SIGN_CLAHE_CLIP`, `SIGN_CLAHE_TILES`, `SIGN_HOG_*`, `SIGN_MARGIN_MIN` | 64, 2.0, (4, 4), 16/8/8/9, 0.5 | crop, HOG, classify |
| `SIGN_SVM_C`, `SIGN_AUG_*` | 1.0; augmentation ranges | `train_signs.py` |
| `SIGN_MODEL_PATH`, `SIGNS_DATA_DIR` | "models/sign_svm.npz", "signs_data" | model, training |
| `SIGN_VOTES_NEEDED`, `SIGN_CLEAR_FRAMES`, `SIGN_BOX_FRAMES` | 3, 5, 5 | `SignVoter` |

### Behaviour, speeds and lane control

| Variable | Value | Used by |
| --- | --- | --- |
| `START_MODE`, `DEFAULT_ACTION`, `STOP_HOLD_S` | "DRIVE", "RIGHT" (decision 042), 3.5 s (decision 046: inside the final's 3-5 s; above `IMU_DRIFT_SETTLE_S` + `IMU_STILL_S`, 2.5 s) | modes, DECIDE, STOP_HOLD |
| `CRUISE_SPEED`, `APPROACH_SPEED`, `CROSS_SPEED`, `REACQUIRE_SPEED` | 0.3, 0.3, 0.3, 0.3 (cruise matches approach) | `target_speed` |
| `KP_LAT`, `KH`, `KD_YAW`, `STEER_SMOOTH`, `STEER_MAX` | 2.0, 0.8, 0.004, 0.5, 0.6 | `LaneController` |
| `LANE_STEER_SPEED_RATIO`, `LANE_GAIN_SPEED_SCALING`, `LANE_GAIN_MIN_SPEED` | 0.7, False, 0.2 | lane steer |
| `REACQUIRE_CONF`, `REACQUIRE_FRAMES` | 0.6, 5 | completion-update rule |
| `REACQUIRE_TIMEOUT_S` | 5.0 s of driving, judging pauses not counted (start value; measure from the loop log's `reacquire_s`) | REACQUIRE → SAFE_STOP "lane not reacquired" |
| `SPEED_MIN_SCALE`, `SPEED_HEADING_SLOW_RAD`, `LANE_CONF_WARN` | 0.4, 0.35 rad, 0.4 | speed, health; APPROACH's heading hold (decision 037) |
| `RECOVER_DEG`, `RECOVER_TIMEOUT_S`, `RECOVER_KP` | 20°, 3.0 s, 0.02 per deg | recovery pivot |
| `LANE_SEARCH_TIMEOUT_S` | 5.0 s of the stopped search after the hold, judging pauses not counted (start value: the owner's policy, decision 049) | SEARCH → SAFE_STOP "lane lost" |
| `SEARCH_HOLD_M`, `SEARCH_HOLD_MAX_S` | 0.50 m, 2.5 s of driving, judging pauses not counted (the owner's policy, decision 059, not measured; at 0.3 the 0.50 m is 1.7-2.1 s, so the distance usually ends the hold) | SEARCH's hold |

### End of the course

| Variable | Value | Used by |
| --- | --- | --- |
| `END_GRASS_MAX_FRAC`, `END_YELLOW_MAX_FRAC`, `END_BRIGHT_MAX_FRAC` | 0.01, 0.001, 0.2 of the far rows (tuned on the 2026-12-10 demo-room recordings, surveyed against every recording) | `end_mat_view` |
| `END_FAR_BANDS` | 2 (tuned 2026-12-13 on every recording, decision 043) | `end_mat_view`: the far rows |
| `END_FRONT_FRAMES`, `END_SIDE_FRAMES` | 5, 3 (start values) | the front cue; the side camera on the mat |
| `END_EXTRA_M` | 0.10 m (the user, 2026-12-13) | FINISHED: driven on after the side camera reads the mat |
| `END_ONTO_MAT_MAX_S` | 7.0 s of driving before the side camera reads the mat (start value: at most 2.02 m, inside the 2.13 m from a late cue to the front leaving the 1.5 m end mat; still to check with a run onto the mat) | FINISHED → SAFE_STOP "end mat not reached" |

### Turns and junction crossing

| Variable | Value | Used by |
| --- | --- | --- |
| `TURN_ANGLE_DEG`, `TURN_SPEED` | 90°, 0.0 (pivot) | TURN |
| `TURN_ADVANCE_MAX_S` | 4.0 s of driving from TURN entry, judging pauses not counted (start value: 0.65 m at 0.235 m/s plus a margin) | advance cap |
| `TURN_KP`, `TURN_MAX_STEER`, `TURN_MIN_STEER` | 0.008 per deg, 0.3 (decision 026), 0.053 (MEASURED on the floor; decision 032) | `turn_steer` |
| `TURN_STALL_DPS`, `TURN_BREAKAWAY_STEER` | 2°/s, 0.2 (start values, decision 044: the mat steering test's lowest step that turned both ways from rest) | `turn_steer` |
| `TURN_TOL_DEG`, `TURN_SETTLE_FRAMES`, `TURN_SETTLE_MAX_DPS` | 3°, 3 loops (start value), 15°/s (decision 026) | `turn_done` |
| `TURN_PIVOT_S_M` | −0.08 m (MEASURED: the estimate reads 8 cm behind the axle at the centre, two left turns) | right turn's advance end |
| `TURN_LEFT_PIVOT1_S_M`, `TURN_LEFT_PIVOT1_DEG`, `TURN_LEFT_DIAGONAL_M` | −0.23 m, 60°, 0.40 m (decision 039: 22 cm tape at −0.23; decision 040: aimed at 22 cm for the expanded wing, diagonal kept) | left turn's two stages |
| `TURN_DIAGONAL_MAX_S`, `TURN_SPEED_FALLBACK_MPS_PER_UNIT` | 5.0 s, 0.78 m/s per unit (MEASURED 2026-11-15) | left turn's diagonal |
| `TURN_HANDOFF_DEG`, `TURN_HANDOFF_CONF` | 15°, 0.6 | handoff rule, assist (a) |
| `TURN_TIMEOUT_S` | 4.0 s, from the start of the pivot | TURN |
| `VISION_TURN_STEER` | 0.3 | `vision_turn_steer` |
| `HOLD_KP`, `CROSS_TIMEOUT_S` | 0.01 per deg, 6.0 s of driving | CROSS, advance |
| `TURN_FRONT_ASSIST_ENABLED` | False (off until course trials compare it, decision 030) | assist (a) |
| `TURN_SIDE_ASSIST_ENABLED`, `SIDE_AXLE_LINE_TOL_M`, `SIDE_AXLE_LINE_FRAMES` | True, 0.09 m (MEASURED: three taped right turns, 2026-12-09), 2 | assist (b), right turns (decision 035) |
| `TURN_LEFT_PIVOT1_LINE_M`, `SIDE_LEFT_LINE_LEAD_M`, `SIDE_ASSIST_S_LATE_M` | 0.22 m (the aim, decision 040), 0.04 m (MEASURED, tape 2026-12-10), 0.06 m | assist (b), left pivot 1 (decision 039) |

### IMU and road yaw

| Variable | Value | Used by |
| --- | --- | --- |
| `IMU_I2C_ADDR`, `IMU_YAW_SIGN`, `IMU_GYRO_SIGN` | 0x28, −1, 1 (confirmed on the bench) | `ImuReader` |
| `IMU_MAX_RATE_DPS`, `IMU_MAX_REJECTS`, `IMU_MODE_SETTLE_S`, `IMU_JOIN_TIMEOUT_S` | 300, 5, 0.05 s, 1.0 s | gates, start, close |
| `IMU_DRIFT_SETTLE_S`, `IMU_STILL_S`, `IMU_DRIFT_MAX_DPS`, `IMU_DRIFT_WARN_DPS`, `IMU_CALIB_WAIT_S` | 0.5 s, 2.0 s, 0.1, 0.05 °/s, 10 s | drift, IDLE |
| `ROAD_YAW_ALPHA`, `ROAD_YAW_MIN_CONF`, `ROAD_YAW_MAX_RATE_DPS`, `ROAD_YAW_STALE_S` | 0.05, 0.7, 10 °/s, 5 s | `RoadYawTracker`, health |
| `DRIFT_TEST_PRINT_HZ`, `DRIFT_TEST_SPEED`, `DRIFT_TEST_SIGN_MIN_DPS` | 10 Hz, 0.3, 5.0 °/s | `tools/imu_drift_test.py` |

### Sabertooth, steering response and motors

| Variable | Value | Used by |
| --- | --- | --- |
| `SABER_PORT`, `SABER_BAUD`, `SABER_ADDRESS` | /dev/ttyAMA0, 9600, 128 | `SabertoothDriver` |
| `SABER_TIMEOUT_MS`, `SABER_STARTUP_WAIT_S`, `SABER_READ_TIMEOUT_S`, `SABER_HW_DEADBAND` | 200 ms, 2.0 s, 0.1 s, 5 | `open` |
| `LEFT_CHANNEL`, `RIGHT_CHANNEL`, `LEFT_INVERT`, `RIGHT_INVERT` | 2, 1, True, True (confirmed on the bench) | `set` |
| `STEER_GAIN`, `MOTOR_DEADBAND` | 1.0, 0.15 | `mix`, `set` |
| `STEER_YAW_DPS_PER_UNIT`, `STEER_DEADBAND`, `STEER_DEADBAND_RAMP`, `STEER_TRIM` | MEASURED on the mats at 0 and 0.3; 0.063 (MEASURED on the floor; decision 032); 0.02; MEASURED on the mats | `mix`, sim |
| `MOTOR_DEAD_TIME_S`, `MOTOR_LAG_S`, `CAMERA_LATENCY_S`, `PIVOT_DPS_PER_UNIT`, `PIVOT_LAG_S`, `PIVOT_MAX_DPS` | 0.054, 0.07 (MEASURED), None, 400°/s per unit, 0.12 s, 195°/s (FITTED to eight mat pivots, decision 026) | sim |
| `SPEED_MPS_PER_UNIT` | 0.982 (MEASURED, steering test on the mats) | sim, steering tools, start values |
| `STEER_TEST_*` | test plan | `tools/steer_test.py` |

### Display, operator, logs and vision worker

| Variable | Value | Used by |
| --- | --- | --- |
| `UI_ENABLED`, `UI_HZ`, `UI_IMAGE_EVERY`, `DISPLAY_SIZE`, `UI_START_VIEW` | True, 10, 3, (800, 480), "drive" | operator process |
| `UI_VIEW_STALE_S`, `UI_CHART_S`, `UI_CHART_LAT_M`, `UI_CHART_GAP_S`, `UI_CMD_QUEUE_SIZE`, `UI_STOP_TIMEOUT_S`, `UI_FONT`, `UI_FONT_BOLD` | 1.0 s, 5.0 s, 0.10 m, 0.3 s, 8, 1.0 s, Piboto | display |
| `CAM_FPS_MIN`, `STATUS_PRINT_S`, `OVERRUN_WINDOW_S` | 20 fps, 1.0 s, 1.0 s | health, terminal |
| `LOOP_LOG_ENABLED`, `LOOP_LOG_DIR` | True, "logs" | `LoopLog` |
| `PS5_BUTTONS` | Cross START, R1 STOP, Triangle RECORD, D-pad modes (Left Manual Course, Up Lane Centering, Right Drive, Down Sign Reading), Square Drive with Pauses (decision 057), Circle the override (decision 059), Options next view | `Gamepad` |
| `MANUAL_DRIVE_ENABLED`, `MANUAL_INPUT_TIMEOUT_S` | True, 0.4 s | `ManualControl` |
| `RECORD_DIR`, `RECORD_PNG_LEVEL`, `RECORD_QUEUE` | "recordings", 1, 60 | `RunRecorder` |
| `AUDIO_ENABLED`, `AUDIO_VOLUME`, `AUDIO_DIR`, `AUDIO_TTS_SCALE`, `AUDIO_RENDER_TIMEOUT_S`, `AUDIO_GAP_S` | True, 0.7, "audio", 2.0, 10 s, 0.2 s | `Announcer` |
| `MODE_LABELS`, `SIGN_PHRASES`, `ZONE_PHRASES`, `STATE_PHRASES`, `STOP_REASON_PHRASES` | text (decision 045: the state keys and the reasons) | banner, speech |
| `ZONE_STRIP_LABELS` | the banner's zone strip cells (decision 052) | banner, replay |
| `DRIVE_SPOKEN_ZONES` | ENTERING "Entering", EXITING "Exiting": the zones spoken in DRIVE and their words; the owner's policy (decisions 052, 060) | speech |
| `LANE_CENTRE_SPOKEN_ZONES` | none: the zones spoken in Lane Centering; the owner's policy (decision 058) | speech |
| `DRIVE_SILENT_STATES` | LANE_FOLLOW_FROM_REACQUIRE: `STATE_PHRASES` keys not spoken in DRIVE or DRIVE_PAUSED; the owner's policy (decisions 056, 057) | speech |
| `F1_INTERVAL_S`, `F1_DIR`, `F1_FILES`, `F1_VOLUME` | (8, 15) s; "f1"; the owner's WAVs by name; 0.7. The owner's policy values (decisions 054, 055) | Station 2's F1 sounds |
| `OFF_CENTRE_M`, `OFF_CENTRE_S`, `CENTRED_M`, `CENTRED_S` | 0.05 m for 0.3 s; 0.025 m for 0.5 s: Lane Centering's offset phrases. Start values, not measured (decision 053) | speech |
| `VISION_WORKER_ENABLED`, `VISION_STALE_S`, `VISION_WAIT_S`, `VISION_STOP_TIMEOUT_S` | False, 0.5 s, 0.2 s, 1.0 s | vision worker |
| Annotation colours (`*_COLOUR`) | BGR | overlays |

Calibration tool settings (`CALIB_*`) are listed in Front camera calibration.

## Testing and tools

Nothing merges until its tests pass (`./run_tests.sh` from `autonomous/`, about
1 minute on the Pi: parallel workers, then the `realtime` timing tests alone; scikit-learn tests skip on the Pi). `recordings/` is
git-ignored, so tests use the frames committed in `test/data/` (`no_sign`,
`junction`, `junction_seq`, `seam`, `side`, `end_mat`).

| Tool | Job |
| --- | --- |
| `tools/record.py` (`--side`) | Record the front camera (and the side camera on the same clock) |
| `tools/replay.py` (`--save`, `--screen`) | Front perception → fusion → lane drive → mix, signs and location on a recording; `--screen` runs `tools/replay_screen.py` on the 7" display with loop-log telemetry |
| `tools/tune_colors.py` (`--survey`, `--check`) | Guided colour tuning on the display (yellow, road, PAUSE red); APPLY writes `config.py`. Taps don't set the road's dark cut limits; `--survey` prints the raw Otsu cut over recordings, how often `ROAD_V_T_MIN`/`MAX` clip it, and the lane found. `--check` is the colour check (live, or on recordings): the share of the road `ROAD_S_MAX` turns away, the road's saturation, lane conf and the exposure lock |
| `tools/compare_cuts.py` | Fixed 146, raw Otsu and the `ROAD_V_T_MIN`-`MAX` clamp compared per recording (lane found, lane conf p10 / p50, crossing and flare cue frames) and the false cues on `test/data/seam/`; prints only |
| `tools/calibrate.py`, `tools/calib_ui.py`, `tools/side_calib_ui.py` | Front camera calibration; the side camera's ground fit (`side_calib_ui`, `calibrate.py side`) (below) |
| `tools/config_writer.py` | Writes named values into `config.py` (backup `config.py.bak`) |
| `tools/steer_test.py`, `tools/steer_report.py` | Steering response test (below) |
| `tools/lane_sim.py` | Closed-loop lane-following sim with the measured response |
| `tools/imu_drift_test.py` | IMU sign check and drift, motors off and on |
| `tools/collect_signs.py`, `tools/train_signs.py` | Sign crops and training (laptop) |
| `tools/side_fixes.py` (`--tape`, `--save`) | Measures the side camera's edges against the estimate or a tape |
| `tools/weave_report.py` | Compares loop logs (lateral RMS, steer sign changes) |
| `tools/menu.py` | Tools menu on the display |
| `tools/calib_status.py`, `tools/guide_draw.py`, `tools/recording.py`, `tools/ui_demo.py`, `tools/make_board.py` | Shared helpers, demo packets, the printable calibration board |

**Tools menu** (`python -m tools.menu`): DRIVE, CAMERA CHECK, CALIBRATE,
SIDE CALIB, STEERING TEST, IMU CHECK, RECORD, REPLAY, LENS STEP, TUNE COLOURS, COLOUR CHECK. The tile that
needs doing is outlined (camera check older than `CALIB_CHECK_MAX_AGE_H`, no
side ground fit yet, or the steering test not yet run). Screen tools take the display over; terminal
tools keep the menu with a STOP button. A Ctrl-C in the terminal during a
screen tool reaches the tool too: the menu waits for the tool's own shutdown,
never killing it, then quits. The menu re-reads `config.py` when a tool returns.

**Order of testing on the robot**

1. Record the course in room light and in daylight; tune colours on the
   recordings; run the colour check in each new light (P2b).
2. Front camera: board session (`calib_ui`), then the camera check before every
   session.
3. Signs: collect, sort, train, check held-out accuracy.
4. Bench, wheels off the ground: steer + turns left, a left turn by hand raises
   yaw, channels and inverts, `MOTOR_DEADBAND`; kill the program and confirm the
   serial timeout stops the wheels.
5. `imu_drift_test.py`; steering test on the course mats; camera latency from a loop
   log; `lane_sim` against a real 5 cm offset start.
6. Kill the operator process while the robot runs on the stand: the loop must
   not notice.
7. Side camera: check the live view, measure the edges with a tape
   (`side_fixes --tape`), then the ground fit (SIDE CALIB).
8. Junctions: QUIZ_INTERSECTION on the mat; then DRIVE with each sign and the
   turn trials (Turn service, Test and evidence plan).
9. Profile on the Pi against the budgets in Processes and threads.

### Front camera calibration

One letter-size chessboard (`docs/calibration_board.pdf`, 5 × 4 inner corners,
36.3 mm squares as printed), photographed at about 10 measured spots, fits one
ground homography that covers every band. `tools/calib_ui.py` guides it on the
display; `tools/calibrate.py` does the maths and runs from the command line.

**Setup:** robot on the mat, camera in its driving mount; mark the rear-axle
midpoint; tape a tape measure forward along the centreline; measure one printed
square.

| Screen | What happens |
| --- | --- |
| WELCOME | Checklist; square size and road width |
| PLACE | Live view with the whole board drawn (the 5 × 4 detected inner corners extended one square to the printed edge; the fit uses only the inner corners); the spot from `CALIB_POSITIONS`; an outline of where the board should appear |
| CONFIRM | Enter where the board really is (tape reading, offset); KEEP or RETAKE |
| RESULTS | Each board's error against a fit made without it, with a hint; the check photo's PASS/FAIL; bands old → new; APPLY |
| APPLIED | What was written, the check spot to tape, next steps |

- The check photo is never used in the fit; its taped spot becomes the
  pre-session check (`calib_ui --check`, `CALIB_CHECK_TOL_M`).
- Recalibrating keeps the `FRONT_BANDS` rows (`calibrate.py fit --new-rows`
  spreads them over the covered rows instead).
- APPLY writes `FRONT_BANDS`, `FRONT_GROUND_H`, `CALIB_SQUARE_M`,
  `ROAD_WIDTH_M` and the check spot through `config_writer`.
- Lens step (`calib_ui --lens`, optional): only when edge boards fit more than
  `CALIB_LENS_EDGE_RATIO` worse than central ones.
- Without the display: photos with `tools/record.py`, `positions.csv` by hand,
  `python -m tools.calibrate fit <folder> [--apply]`.

| Variable | Value | Used by |
| --- | --- | --- |
| `CALIB_DIR`, `CALIB_UI_HZ`, `CALIB_STILL_PX` | "calibration", 15 Hz, 1.5 px | sessions, screen |
| `CALIB_SQUARE_M`, `CALIB_PATTERN` | 0.0363 m (MEASURED), (5, 4) | detection, fit |
| `CALIB_POSITIONS`, `CALIB_MIN_FIT_BOARDS`, `CALIB_BAND_COUNT`, `CALIB_BAND_FILL` | 9 fit spots 0.66-1.15 m and 1 check spot, 4, 5, 0.75 | PLACE, fit |
| `CALIB_BOARD_RMS_WARN_M`, `CALIB_BOARD_OFFSET_WARN_M`, `CALIB_HOLDOUT_TOL_M`, `CALIB_CHECK_TOL_M` | 0.003, 0.004, 0.005, 0.005 m | hints, PASS |
| `CALIB_CHECK_NEAR_M`, `CALIB_CHECK_LATERAL_M`, `CALIB_CHECK_MAX_AGE_H` | None (retake the check photo), None, 12 h | pre-session check |
| `CALIB_LENS_*` | ratio 2.0, 12 photos, 7 cells, 40 px, 0.8 px, 1.0 mm | lens step |

### Side camera calibration

The same board fits one homography for the side camera (turn step 6,
decision 033): upright side px, as side perception sees them (240 × 320),
to (forward_m, lateral_m) from the rear axle. `axle_line_x` reads
the crossing road's yellow line through it. `tools/side_calib_ui.py` guides
it on the display (menu tile SIDE CALIB); `tools/calibrate.py side` does the
maths and runs from the command line.

The photos are taken at `SIDE_CAPTURE_SIZE` (768 × 1024 upright, the whole
sensor, not shrunk): a board 42-53 cm out isn't found in the 240 × 320
frames at all. Their corners are scaled down to the 240 × 320 frames for the
fit. The live view searches a half-size frame (the fast search misses far
boards; the full one takes about 0.4 s a frame at full size with no board).

What the camera sees, from the first board (about): 20-24 cm along the robot
close in (about −2 to +20 cm from the rear axle), 31 cm at 36 cm out, 43 cm
at 52 cm out. Close in, the letter-size board fits only centred about 8 cm
ahead; the last 2-3 cm to the axle there are reached by the fit, not by a
board.

`SIDE_GROUND_H` is MEASURED (2026-12-09, `calibration/side_20261209_171647`,
on the floor): the check board reads 2.9 mm average, 5.1 mm worst (limit
10 mm). Each fit board against a fit without it: 3.0-3.8 mm close in (29 and
36 cm, centre +6 / +8 cm), 5.6 mm at 36 cm, +12 cm, 7.0-8.7 mm at 42 cm, with
no consistent offset: the lens's bend, largest towards the edges of the view,
which one homography can't follow. Under the 10 mm target, so no side lens
step.

**Setup:** robot on a straight, square to the road; mark the rear-axle line
on the mat out to the right and lay a tape measure along it, 0 under the
centreline: the front's tape, turned to the right. Each board is placed and
measured as for the front: long side along the robot, square to the tape;
`near_m` is the tape reading at its nearest row of inner corners (the row
closest to the robot), `lateral_m` how far its centre sits ahead (+) or
behind (−) the tape. The fit takes the board's orientation from the photo.

| Screen | What happens |
| --- | --- |
| WELCOME | Checklist; square size |
| PLACE | Live upright side view with the found board in green (and, once `SIDE_GROUND_H` is set, where the spot should appear in purple), beside a top-down map: the tape with its readings and every spot's board (this one amber, done ones green), its nearest inner row drawn thick |
| CONFIRM | Enter where the board really is (tape reading at the nearest row, centre ahead of the tape); KEEP or RETAKE |
| RESULTS | Each board's error against a fit made without it, with a hint; the check photo's PASS/FAIL; VIEW (the preview); APPLY |
| APPLIED | What was written and the check verdict |

It is `calib_ui`'s `CalibApp` with the side camera (`SideLiveBoard`: the
webcam's frames turned upright) and the side spots, wording, fit and APPLY
(`SideCalibApp`); `--resume F` carries on a session or refits it.

- Without the display: `python -m tools.calibrate side capture N [--folder F]
  [--near-m X --lateral-m Y]` takes one full-size upright frame (after `CAM_WARMUP_S`, so the
  webcam's auto exposure settles) for spot N of `CALIB_SIDE_POSITIONS`,
  with the real spot if the board isn't on the listed one. It keeps the
  photo only if the whole board is found clear of the robot; a retake of the
  spot replaces it.
- `python -m tools.calibrate side fit F [--apply]` scores each fit board
  against a fit made without it (the hint says ahead / back / out / in), the
  check board against the full fit (PASS: mean error within
  `CALIB_SIDE_HOLDOUT_TOL_M`), and draws `preview.png`: every board's corners
  and lines of equal forward distance every 5 cm, the rear axle in yellow.
  APPLY writes `SIDE_GROUND_H`.
- No lens correction: a lens step for the side camera is added only if the
  boards near the edge of the view fit much worse than the central ones.

| Variable | Value | Used by |
| --- | --- | --- |
| `CALIB_SIDE_POSITIONS` | 5 fit spots (nearest rows at 29, 36 and 42 cm on the tape, centres +0.03 to +0.14 m ahead) and 1 check spot (33 cm, +0.09 m) | `side_calib_ui`, `side capture` |
| `CALIB_SIDE_HOLDOUT_TOL_M` | 0.01 m (the pivot lands 0-1.4 cm from the centre today) | `side fit` PASS |
| `CALIB_SQUARE_M`, `CALIB_PATTERN`, `CALIB_MIN_FIT_BOARDS`, `CALIB_BOARD_*_WARN_M` | shared with the front | detection, fit, hints |

### Steering response test

`tools/steer_test.py` measures how the robot really turns, guided on the
display; `tools/steer_report.py` analyses it (`--apply` writes the values). It
runs on the course mats: the robot skid-steers, so its turn response depends on
the surface (on 2026-12-08 the floor gave a pivot gain of 368, the mats 328 the
next day). It tests the speed the
robot drives at, `STEER_TEST_SPEEDS` (0.3), plus pivots. The wheels move: about
1 m of mat ahead and room either side; STOP, Space, Esc or Enter stops them (the
gamepad is not read, so R1 does nothing here).

| Screen | What happens |
| --- | --- |
| WELCOME | Safety and setup; waits for a valid, calibrated IMU |
| READY / RUNNING | Each run; STOP, Space, Esc or Enter stops the wheels. Each stop between pivot steps lasts at least `STEER_TEST_SETTLE_S` and until the yaw rate has stayed under `STEER_TEST_SETTLED_DPS` for the baseline window (at most `STEER_TEST_SETTLE_MAX_S`; a step after a stop that never settled has no baseline and is dropped) |
| DISTANCE | Taped distance after each straight run |
| RESULTS | Gain, deadband, drift and trim, m/s per speed; dead time and lag; APPLY |
| LATENCY | Camera latency from the newest loop log |

| Measure | Sets |
| --- | --- |
| Turn gain and deadband per speed | `STEER_YAW_DPS_PER_UNIT`, `STEER_DEADBAND` |
| Pivot deadband + margin | `TURN_MIN_STEER` |
| Dead time, lag | `MOTOR_DEAD_TIME_S`, `MOTOR_LAG_S` |
| Drift → trim | `STEER_TRIM` |
| Forward speed | `SPEED_MPS_PER_UNIT` |
| Camera latency (loop log) | `CAMERA_LATENCY_S` |

On the mats the turn rate rises along a curve with steer rather than a line (at
speed 0.3: about 54 deg/s per unit at steer 0.05, 280 at 0.3), so the fitted
deadband (0.092) overstates what small corrections need. `STEER_DEADBAND` and
`TURN_MIN_STEER` therefore keep their floor values; APPLY is not used, the other
values are written by hand (decision 032, BUILD_STATUS row 46).

`mix()` adds the trim for the current speed and lifts non-zero steer by the
deadband, blended over `STEER_DEADBAND_RAMP`, capped so a lane command at the
arc limit never reverses the inner wheel. `tools/lane_sim.py` uses the same
numbers; with `--log` it scores a real run's first lane-following stretch.

## Assumptions and open questions

- [ ] **Side camera:** whether the right drive wheel shows at the rear edge
  of the view.
- [ ] **Side camera exposure:** auto (aperture priority), gain 0, dynamic frame
  rate on. The 2026-11-16 side frames are almost black: check the live view.
- [ ] **End mat:** a run onto it on the robot (where it stops, the time from
  the cue to the side camera's reading, for `END_ONTO_MAT_MAX_S`); and the end
  cue in sunny afternoon light (the 2026-12-10 recordings were cloudy).
- [ ] **Robot front:** the front is 0.33 m ahead of the rear axle; re-measure if
  a front piece is added (the zones are taped at the rear axle, so they don't
  move).
- [ ] **`RECOVER_DEG` (decision 049, option C):** 20° today. By the front
  bands' geometry (not measured) the line leaves every band at about 16° off
  the road, so a knock of about 16-20° loses the lane without starting the
  recovery pivot (SEARCH then holds `road_yaw` and faces the road, after `LANE_LOST_TIMEOUT_S`). To set it: drive a few laps in DRIVE, run
  `python -m tools.weave_report` on the loop logs, and read the off-road
  numbers (the size of `yaw_off_road_deg` on LANE_FOLLOW rows: median, 99th
  percentile, largest, share past `RECOVER_DEG`). The new value goes above the
  largest seen on straights with nothing wrong, so ordinary weaving never
  pivots, and below where the push test shows the lane dropping. If the two
  overlap, it stays at 20°. Until then it is unchanged.
- [ ] **Station 4 start distance:** at least 1.5 m (rear axle) from what is
  recorded; how far back each sign still reads, and where each leaves the
  view, is to measure (Run modes, Lining up a one-junction run).
- [ ] **Offset phrase limits** (`OFF_CENTRE_M`, `CENTRED_M` and their hold
  times, decision 053): start values from the recorded spread on straights.
  To measure: Lane Centering, offset starts of 5, 10 and 15 cm left and right,
  each recorded (Triangle); in the loop log `lateral_err_m` shows how far and
  how long it is off and when it settles. Set them so every offset start
  speaks Correcting once and Centred once and a centred start says neither (a
  5 cm start sits at the 5 cm limit and may say nothing).
- [ ] **F1 sounds:** `F1_VOLUME` to set by ear over the motors, in the room.
- [ ] **DRIVE speech:** "Entering" and "Exiting" only (decisions 052, 060); to hear on
  the course over the motors, at 0.3.

### Sources

- Week 13 brief: `docs/course/RS_Week13_turn_service.pdf`
- [Dimension Engineering: Sabertooth 2x12 user's guide](https://www.dimensionengineering.com/datasheets/Sabertooth2x12.pdf) (DIP modes, 9600 baud default, commands 14, 15, 17, S2 stop)
- [Dimension Engineering: Sabertooth packet serial library](https://dimensionengineering.com/software/SabertoothArduinoLibrary/html) (address 128)
- [Raspberry Pi documentation: UART on the Pi 5](https://github.com/raspberrypi/documentation/pull/3294/files) (/dev/serial0 is the debug UART)

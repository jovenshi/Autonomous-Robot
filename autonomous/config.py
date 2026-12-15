"""Every tunable lives here, once. Nothing else in the code defines a number.

Callers do `import config as cfg` and pass the module wherever a function
takes `cfg`.

Values are starting points to tune on the course, not tested settings.
    MEASURED  -> set from tools/calibrate.py (or measured on the course)
    TUNED     -> set from tools/tune_colors.py under the course lighting
    CONFIRM   -> depends on a hardware or course fact still open
A value of None means it has not been measured or confirmed yet.

Sizes are (width, height) in pixels.
"""

# ---------------------------------------------------------------- timing

CONTROL_HZ = 30                 # Hz
IMU_HZ = 50                     # Hz
CAM_FPS = 30                    # fps
MAX_OBS_AGE_S = 0.15            # s; raise if the webcam's measured latency needs it
LANE_LOST_TIMEOUT_S = 0.5       # s

# ---------------------------------------------------------------- cameras and geometry

FRONT_CAM_NUM = 0
SIDE_CAM_DEVICE = "/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Webcam_Webcam-video-index0"
SIDE_CAM_FOURCC = "MJPG"         # MEASURED 2026-11-15: this webcam gives YUYV at 3 fps (though it lists 30), MJPG at 19 fps
FRONT_SIZE = (640, 480)
FRONT_LANE_SIZE = (320, 240)
SIDE_SIZE = (320, 240)          # the side frames as the webcam gives them (shrunk); perception turns them upright (SIDE_ROTATE)
SIDE_CAPTURE_SIZE = (1024, 768) # MEASURED 2026-11-15: this webcam's 320x240 is a crop of the sensor; 1024x768 sees the whole sensor (about 3x wider) at the same 18.5 fps, shrunk to SIDE_SIZE
FRONT_LENS_POSITION = 2.0       # dioptres (1 / focus distance in m); MEASURED; Camera Module 3 manual focus
CAM_READ_RETRY_S = 0.01         # s; pause after a failed read before trying again
CAM_FPS_WINDOW_S = 1.0          # s; window over which fps() is measured

# MEASURED: 7 bands of (y_top, y_bottom, forward_m from the rear axle,
# half_road_px, m_per_px); y values in FRONT_LANE_SIZE pixels.
# From the 2026-11-15 15:24 board session (9 boards, 0.66-1.17 m, 5 x 4 corners,
# 36.3 mm squares; 4 mm RMS). Bands 1 and 7 lie just outside the rows the boards
# covered (extrapolated); bands 2-6 are measured.
FRONT_BANDS = [
    (91, 107, 1.2884, 64, 0.002372),
    (112, 128, 1.0976, 77, 0.001981),
    (133, 149, 0.9608, 90, 0.001701),
    (154, 170, 0.8579, 102, 0.001491),
    (175, 191, 0.7777, 115, 0.001326),
    (196, 212, 0.7134, 128, 0.001195),
    (217, 233, 0.6608, 140, 0.001087),
]

MIN_LINE_PX = 30                # pixels per band
LINE_WINDOW_PX = 10             # px (lane size); yellow is only counted this close to its densest column
ROAD_COL_FRAC = 0.5             # a band column counts as road if this fraction of its rows is road
ROAD_GAP_MAX_PX = 8             # gaps in the road this narrow (px, lane size) are bridged
ROAD_LINE_GAP_PX = 25           # px (lane size); wider than the line, so the road span bridges it
FRONT_FIT_RMS_MAX_M = 0.03      # m; fit error at which front lane conf falls to 0
LANE_SEARCH_M = 0.06            # m; yellow is searched for this far either side of the last fit
LANE_SEARCH_MAX_AGE_S = 0.2     # s; an older fit switches the window off (full-width search)
LANE_SEARCH_MIN_CONF = 0.5      # conf a fit needs before it sets the next window
LANE_OUTLIER_M = 0.015          # m; a band point missing the fit by more is dropped
LANE_MIN_KEEP = 3               # band points always kept, however bad
LANE_EDGE_WEIGHT = 0.5          # weight of a road-edge point (dash gap) vs a yellow point
ROAD_WIDTH_M = 0.305            # m, edge to edge; MEASURED (matches the current FRONT_BANDS)

# MEASURED by tools/calib_ui.py (or tools/calibrate.py fit): written there on APPLY.
# FRONT_GROUND_H maps FRONT_LANE_SIZE pixels (lens-corrected when the lens
# values are set) to (forward_m, lateral_m) from the rear axle. Perception
# uses FRONT_BANDS only; the homography is kept for the pre-session check.
FRONT_GROUND_H = [
    [0.000831925, 0.019761384, 18.748112884],
    [0.038363215, -0.00181753, -5.873573708],
    [0.000894854, 0.15182491, 1.0],
]
FRONT_CAM_MATRIX = [
    [954.823649, 0.0, 308.210528],
    [0.0, 958.079389, 244.134417],
    [0.0, 0.0, 1.0],
]
FRONT_DIST_COEFFS = [-0.09618032, 1.931113, -0.00017002, -0.00429906, -7.76626041] # MEASURED (lens step, optional): OpenCV distortion coefficients

# ---------------------------------------------------------------- calibration (tools/calib_ui.py)

CALIB_DIR = "calibration"       # relative to autonomous/; one folder per session
CALIB_UI_HZ = 15                # Hz; guided screen redraw (live camera view)
CALIB_STILL_PX = 1.5            # px; board corners moving less than this per frame count as still
CALIB_SQUARE_M = 0.0363         # m; MEASURED on the printed docs/calibration_board.pdf (nominal 38 mm; printers rescale)
CALIB_PATTERN = (5, 4)          # inner corners (across, along); a 6 x 5-square board (fills letter paper)
CALIB_BAND_COUNT = 5
CALIB_BAND_FILL = 0.75          # fraction of each band slot a band covers
CALIB_MIN_FIT_BOARDS = 4        # board photos needed before a fit is allowed
# Suggested board spots: (nearest inner-corner row from the rear axle, board
# centre right of the centreline tape, role). "fit" photos make the fit; the
# "check" photo is held back to verify it and becomes the taped check spot.
# Slide a board until it is fully in view if needed and enter where it really is.
CALIB_POSITIONS = (
    (0.66, 0.00, "fit"), (0.72, -0.08, "fit"), (0.72, 0.08, "fit"),
    (0.85, 0.00, "fit"), (0.95, 0.00, "fit"), (1.05, 0.00, "fit"),
    (1.15, 0.00, "fit"), (1.15, -0.10, "fit"), (1.15, 0.10, "fit"),
    (0.88, 0.05, "check"),
)
CALIB_BOARD_RMS_WARN_M = 0.003  # m; a board fitting worse than this is flagged
CALIB_BOARD_OFFSET_WARN_M = 0.004   # m; a board's mean miss this large suggests a mis-measured spot
CALIB_HOLDOUT_TOL_M = 0.005     # m; mean error on the held-back photo for a PASS
# Side camera spots (tools/side_calib_ui.py, calibrate.py side capture),
# measured as the front's with the tape run out to the right along the
# rear-axle mark (0 under the centreline): (near_m: tape reading at the
# board's nearest row of inner corners; lateral_m: board centre, m ahead (+)
# or behind (-) the tape; role). The board lies long side along the robot.
# Chosen 2026-12-09 from what the camera sees (from one board, about): the
# view is 20-24 cm along the robot close in (about -2 to +20 cm from the rear
# axle), 31 cm at 36 cm out, 43 cm at 52 cm out. So close in the board fits
# only centred about 8 cm ahead; further out there is room either side.
# At 50 cm a board centred on the axle ran off the rear edge and its rows
# were flattened to about 25 px at full size (2026-12-09): no 50 cm row.
CALIB_SIDE_POSITIONS = (
    (0.29, 0.08, "fit"), (0.42, 0.03, "fit"), (0.42, 0.14, "fit"),
    (0.36, 0.06, "fit"), (0.36, 0.12, "fit"),
    (0.33, 0.09, "check"),
)
CALIB_SIDE_HOLDOUT_TOL_M = 0.01 # m; mean error on the side check photo for a PASS (the pivot lands 0-1.4 cm from the centre)
CALIB_CHECK_TOL_M = 0.005       # m; mean error for the pre-session check to PASS
CALIB_CHECK_MAX_AGE_H = 12      # h; an older PASS shows as "not checked" in the start-up checks
CALIB_LENS_EDGE_RATIO = 2.0     # edge boards fitting this much worse than centre ones -> lens hint
CALIB_CHECK_NEAR_M = None       # m; MEASURED: the taped check spot (set on APPLY); cleared: the 2026-11-15 spot read ~9 mm off (FAILED), retake the check photo
CALIB_CHECK_LATERAL_M = None    # m; MEASURED: the taped check spot (set on APPLY)
CALIB_LENS_MIN_PHOTOS = 12      # lens step: photos needed
CALIB_LENS_MIN_CELLS = 7        # lens step: of the 3 x 3 image cells, how many corners must reach
CALIB_LENS_NEW_PX = 40          # px; a lens photo must move the board this far from earlier ones
CALIB_LENS_RMS_WARN_PX = 0.8    # px; lens fit error above this: retake blurry or bent photos
CALIB_LENS_NEGLIGIBLE_MM = 1.0  # mm; lens correction moving band points less than this is not worth applying

# ---------------------------------------------------------------- exposure and lighting

EXPOSURE_MODE = "locked"        # 'locked', 'managed' or 'auto'; CONFIRM once lighting is known
CAM_WARMUP_S = 2.0              # s
EXPOSURE_MAX_US = 10000         # µs
EXPOSURE_TARGET_V = None        # 0-255; None = use the brightness measured at lock time
EXPOSURE_STEP = 0.1             # fraction per step
EXPOSURE_CHECK_FRAMES = 15      # frames
EXPOSURE_MIN_US = 100           # µs; floor when darkening in managed mode
EXPOSURE_TOL_V = 10             # 0-255; managed mode leaves exposure alone within this of the target
EXPOSURE_GAIN_MIN = 1.0         # analogue gain floor (CSI scale; CONFIRM for the webcam)
EXPOSURE_GAIN_MAX = 8.0         # analogue gain ceiling (CSI scale; CONFIRM for the webcam)
USB_LOCK_EXPOSURE_US = None     # MEASURED on the bench: used if a camera's exposure readback is unusable
USB_LOCK_GAIN = None            # MEASURED on the bench: used with USB_LOCK_EXPOSURE_US
# Webcam exposure through OpenCV's V4L2 properties (replaces USB_EXPOSURE_CTRLS)
USB_AUTO_EXPOSURE_MANUAL = 1    # CAP_PROP_AUTO_EXPOSURE value for manual; CONFIRM on the bench
USB_AUTO_EXPOSURE_AUTO = 3      # CAP_PROP_AUTO_EXPOSURE value for auto; CONFIRM on the bench
USB_EXPOSURE_UNIT_US = 100      # µs per CAP_PROP_EXPOSURE step; CONFIRM on the bench
DARK_WARN_V = 40                # 0-255
BRIGHT_WARN_V = 220             # 0-255

# ---------------------------------------------------------------- colour tests (TUNED)
# From the test. Yellow MEASURED on run_20261116_154123 (the test lighting):
# dashes H 24-29, S 134-220, V 84-182; grass from H 33; road H ~105.
YELLOW_H_MIN = 18
YELLOW_H_MAX = 31
YELLOW_S_MIN = 110
YELLOW_V_MIN = 70
ROAD_S_MAX = 110                # front camera. TUNED 2026-12-08 (P2c, decision 028) from a sweep of 90 / 110 / 130 over every
# December recording: at 90 a bluer colour lock (run_20261208_155850 / 155916) puts the blue-grey road above it and
# the flare is lost (4 / 10 frames); at 110 69 / 73, the runs that worked unchanged, no false cue on test/data/seam/;
# 130 adds about 30 crossing and flare frames on two daylight runs (153841, 153905) and gains nothing
SIDE_ROAD_S_MAX = 90           # side camera (no green test there). TUNED 2026-12-08 (P4) on the new mount: road S at most 69
                               # (99th percentile, all six side recordings); with no limit (255) the edges move under 2 mm
# Colour check (python -m tools.tune_colors --check): run in new lighting.
COLOUR_CHECK_FRAMES = 30        # frames checked (1 s at CAM_FPS)
COLOUR_CHECK_REJECT_MAX = 0.3   # share of the dark, not green lane region ROAD_S_MAX turns away; over it the check fails.
# Start value, a margin warning: first 30 frames of each recording (2026-12-01 to 12-08) at ROAD_S_MAX 110: every normal
# lock 0-13%; the bluest locks seen 38-73% (run_20261208_155850 / 155916, which missed their sign at the old 90 and replay
# correctly at 110; run_20261205_174235, tapedpass_20261205_160504). Recheck when new lighting is recorded.
# The road's dark cut is Otsu on the lane region's V each frame, clamped to
# ROAD_V_T_MIN-ROAD_V_T_MAX (perception/color.road_v_cut). Set from the Otsu
# survey (python -m tools.tune_colors --survey) of the test-room recordings
# run_20261116_145642 / 145722 / 154123: raw Otsu 64-192 (washed out:
# 132-192; test lighting: 64-76). Front camera only: the side camera's band
# has its own cut (SIDE_TWO_TONE_GAP_V, decision 031). 170 costs the
# washed-out run 2 points of lane found (96% against 98%). Room light on 2026-12-01
# (run_20261201_210216 / 210251, new side mount): raw Otsu 125-171, the top
# clips 2% of frames, lane found 100%, lane and junction cues as with 146;
# python -m tools.compare_cuts on all four room-light runs (210216, 210251,
# 211550, 211613): lane found, crossing and flare frames within 1 of 146.
# Daylight, 2026-12-08 (P2c, decision 028; eight daylight runs 153841-155916): raw Otsu 74-249,
# above 170 only on 46 + 45 frames of sun glare in 153841 / 153951 (half the frame white, 1.5 s
# each, both in CROSS, which doesn't use the lane). Raw Otsu finds a lane there but 5-36 cm
# off, so the clamp stays: losing the lane is the safer failure.
ROAD_V_T_MIN = 60
ROAD_V_T_MAX = 170

ROAD_GREEN_H_MIN = 35           # front camera: hue range never taken as road (grass); MEASURED on run_20261116_145722:
ROAD_GREEN_H_MAX = 75           # grass H 42-47, road H 95-110 (2nd percentile 59-70 far off, at dash edges)
ROAD_GREEN_S_MIN = 30           # ...when at least this saturated (grass S 49-90; darker, near-colourless road has a noisy hue)

WHITE_S_MAX = 50
WHITE_V_REL = 0.8               # ratio of the frame's bright percentile
WHITE_V_PCT = 95                # percentile
RED_H_LOW_MAX = 3
RED_H_HIGH_MIN = 170
RED_S_MIN = 121

# ---------------------------------------------------------------- junctions and signs

CROSS_LINE_MIN_FRAC = 0.3       # fraction of width the crossing line's dashes cover once their gaps are closed; TUNED on the signs_* frames (0.32 at 1.6 m, 0.36-0.65 nearer)
CROSS_ROAD_EXTRA_M = 0.15       # m; the road under the crossing line must be this much wider than ROAD_WIDTH_M (the cross road: +0.28 off-centre; our road with a seam: +0.06)
CROSS_ROAD_CHECK_PX = 10        # px (lane size); rows either side of the crossing line that must be that road (a mat seam is 2-3)
CROSS_ROAD_CLOSE_PX = 11        # px (lane size); speckle holes this size closed in that road before its width is measured. TUNED on run_20261201_211550 / 211613 (holes 7-10 px; 7 found 211613's cross road only from 0.88 m, 11 from 1.09 m, 15 no earlier); no crossing cue on test/data/seam/ at 7-15
CROSS_LINE_CLOSE_PX = 61        # px (lane size, odd); dash gaps this wide are closed along a row
CROSS_LINE_TILT_PX = 4          # px; rows searched either side, so a line tilted by the robot's yaw still counts
CROSS_LINE_ROAD_PX = 7          # px (lane size); yellow counts for the crossing line only this close to road
FLARE_STRIP_PX = 4              # px; rows per strip when measuring the road's width
FLARE_CLOSE_PX = 7              # px (lane size); speckle holes in the road mask this size are closed before widths are measured
FLARE_MIN_M = 0.10              # m; road this much wider than at the bottom of the view counts as widened; 0.06 fired on a yawed straight (straight_2) and a thick mat seam (straight_4)
FLARE_WIDE_STRIPS = 3           # widened strips in a row needed (a mat seam is one strip)
FLARE_NORMAL_STRIPS = 3         # strips at the bottom of the view whose median width is the normal road
FLARE_BASE_MAX_M = 0.09         # m; the bottom of the view must be at most this much wider than ROAD_WIDTH_M (straights: +0.02-0.06; inside a corner: more)
FLARE_BASE_MIN_M = -0.09        # m; ...and at most this much narrower: narrower, the road mask is missing road there (washed-out road, run_20261116_145642: -0.12 to -0.22) and normal road beyond read as a flare
# Dash odometry (docs/DESIGN.md, Location service): how far the robot moved
# between two frames, from how far our own line's dashes slid towards it.
# MEASURED on junction_3: dash centres 0.115 m apart (dash ~0.045 m, gap ~0.07 m).
DASH_LAB_B_MIN = 145            # Lab b* (128 = neutral) a dash pixel needs; MEASURED on junction_1-3 (dashes 150-220, road 121-132)
DASH_WINDOW_M = 0.02            # m; yellow this close to the fitted lane line counts as our dash
DASH_GAP_ROWS = 1               # rows; breaks this short inside a dash are bridged (far dashes fragment)
DASH_LEN_MIN_M = 0.015          # m; shorter runs are specks
DASH_LEN_MAX_M = 0.08           # m; longer runs are not one dash
DASH_MAX_STEP_M = 0.05          # m; most a frame-to-frame move can be (under half the 0.115 m spacing)
DASH_MAX_BACK_M = 0.01          # m; a match this far backwards is still taken as noise around 0
DASH_MATCH_TOL_M = 0.012        # m; a dash matches when it moved within this of the shift
DASH_MIN_MATCHES = 2            # dashes that must agree on the shift
DASH_COLOUR = (60, 255, 120)    # BGR annotation colour of a dash centre
CROSS_LINE_COLOUR = (0, 215, 255)   # BGR annotation colours: crossing line,
FLARE_COLOUR = (230, 120, 255)      # where the road starts to widen
SIGN_HZ = 10                    # Hz
# (x, y, w, h) in FRONT_LANE_SIZE px; a candidate's centre must lie inside.
# The signs are front left of the robot (sign quiz, and the junction's far
# left corner), so the left part of the view. None = whole view. Refine
# from the sign recordings.
SIGN_ROI = (0, 0, 176, 240)
# A sign is a white card with a thin black outline around its symbol. The
# outline is the candidate: a thin dark line (perception/color.mask_dark_lines)
# whose convex hull is a rectangle of the outline's shape. Values in
# FRONT_SIZE (full-frame) pixels, from the signs_* recordings of Nov 10:
# outline aspect 1.24-1.61 (median 1.33), hull fill 0.86-0.99, ink 0.13-0.33.
SIGN_LINE_KERNEL_PX = 13        # px; lines thinner than this count as thin
SIGN_LINE_CONTRAST = 25         # grey levels a line must be darker than its surroundings
SIGN_LINE_DILATE_PX = 3         # px; lines are thickened by this to bridge breaks (motion blur)
SIGN_MIN_AREA_PX = 1600         # px²; smallest outline box
SIGN_ASPECT_MIN = 1.1           # outline long side / short side
SIGN_ASPECT_MAX = 1.7
SIGN_FILL_MIN = 0.85            # the outline's hull area / its best-fit rectangle's area
SIGN_INK_MAX = 0.4              # most of the box that may be line: an outline, not a dark patch
SIGN_EDGE_PX = 2                # px; an outline this close to the search region's edge is cut off
SIGN_BBOX_PAD_FRAC = 0.08       # the reported box grows by this fraction per side to take in the card's white margin
SIGN_RED_MIN_FRAC = 0.15        # fraction of crop; a PAUSE needs this much red
SIGN_CROP_PX = 64               # px (square); must match the model file
SIGN_MARGIN_MIN = 0.5           # SVM margin; use the value tools/train_signs.py suggests
SIGN_CLAHE_CLIP = 2.0           # clip limit
SIGN_CLAHE_TILES = (4, 4)       # tile grid
SIGN_HOG_BLOCK_PX = 16          # HOG block, stride, cell (px) and orientation bins; 1,764 values at 64 px.
SIGN_HOG_STRIDE_PX = 8          # Written into the model file by train_signs.py; the Pi reads
SIGN_HOG_CELL_PX = 8            # them back from the file, not from here.
SIGN_HOG_BINS = 9
SIGN_SVM_C = 1.0                # LinearSVC regularisation (tools/train_signs.py, laptop only)
SIGN_AUG_COPIES = 10            # augmented copies per training crop (never flipped: a flipped LEFT is a RIGHT)
SIGN_AUG_BRIGHT = 40            # +/- grey levels added
SIGN_AUG_CONTRAST = 0.25        # +/- fraction of contrast change
SIGN_AUG_ROT_DEG = 8            # +/- degrees
SIGN_AUG_SCALE = 0.10           # +/- fraction
SIGN_AUG_SHIFT_FRAC = 0.05      # +/- fraction of the crop size
SIGN_AUG_BLUR_MAX_PX = 3        # Gaussian blur kernel up to this (odd px; 1 = none)
SIGN_ROI_COLOUR = (255, 166, 88)   # BGR annotation colours: search region,
SIGN_BOX_COLOUR = (80, 185, 63)    # a read sign,
SIGN_NONE_COLOUR = (34, 153, 210)  # a candidate read as no sign
SIGN_MODEL_PATH = "models/sign_svm.npz"   # relative to autonomous/; written by tools/train_signs.py
SIGNS_DATA_DIR = "signs_data"   # relative to autonomous/; crops from tools/collect_signs.py
SIGN_VOTES_NEEDED = 3           # frames
SIGN_CLEAR_FRAMES = 5           # NONE results in a row before the voter drops its sign
SIGN_BOX_FRAMES = 5             # recent boxes the voter reports the median of
DEFAULT_ACTION = "RIGHT"        # name of an Action member: no or an unread sign at DECIDE (decision 042)
STOP_HOLD_S = 3.5               # s; the final's sheet wants a 3-5 s pause. The loop logs held 3.0 s for 3.00-3.03 s (7 pauses,
                                # 2026-12-09/10), on the sheet's lower edge; 3.5 keeps it inside. Must stay above
                                # IMU_DRIFT_SETTLE_S + IMU_STILL_S (2.5 s) so a pause gives a drift reading (decision 046)

# ---------------------------------------------------------------- location zones and quiz modes
# s is the rear axle's distance along the road from the junction centre, in
# metres, negative before the centre (docs/DESIGN.md, Location service).

# Zones, as rear-axle s. READ_SIGN starts when the sign is cut off by the
# edge of the front camera's view (estimation/location.py), at
# READ_SIGN_LATEST_M if it never is. The others are MEASURED 2026-11-15 with
# a tape on the mat (rear axle to the junction centre); on recordings/truth_1
# the estimate was within 2 cm of the tape before the centre and 2-4 cm
# behind it from 0 to +0.30.
READ_SIGN_LATEST_M = -0.93      # m; READ_SIGN starts here if the sign was never seen leaving the view (-0.73, then -0.83, then -0.93: each 10 cm further from the junction, 2026-11-15)
# s at which each zone begins, in driving order: READ_SIGN, PAUSE, ENTERING, TURN, EXITING, CONTINUE.
ZONE_BOUNDS_M = (READ_SIGN_LATEST_M, -0.65, -0.55, -0.10, 0.05, 0.35)  # EXITING 20 cm sooner than first measured (15 cm on the mat, then 5 cm more, 2026-11-15); 2026-11-16: TURN and EXITING 10 cm later, CONTINUE 5 cm later
JUNCTION_CORNER_M = 0.28        # m before the centre where the road starts to widen into the rounded corners (course diagram; also the flare).
                                # A course fact, kept for the synthetic junction in the tests (test_location) and checks; the robot reads none
ZONE_REF_X_M = 0.0              # m ahead of the rear axle of the point whose position decides the zone; 0 = the rear axle (the bounds above are written for it)
SIGN_CUT_EDGE_PX = 8            # px (full frame); a sign box this close to the view's edge is being cut off
SIGN_CUT_READINGS = 2           # sign readings in a row with no box, after one at the edge, that mean the sign is cut off
FLARE_TO_CENTRE_M = 0.18        # m; MEASURED with tools/replay on junction_1-3 (medians 0.175, 0.195, 0.173): from where the flare test fires to the junction centre (it fires ~0.1 m past where the widening starts at ~0.28 m)
ZONE_PAUSE_S = 2.0              # s stopped at each zone change, for the judge (intersection quiz; Drive with Pauses outside TURN)
LOCATION_START_FRAMES = 3       # frames in a row with a camera fix before a junction pass begins
LOCATION_PASS_END_M = 1.0       # m; s at which a pass ends and the tracker waits for the next junction (the quiz drives on in LANE_FOLLOW)
LOCATION_DR_CONF_M = 0.5        # m travelled (dashes or learned speed) since the last camera fix at which LocationObs.conf reaches 0
LOCATION_SPEED_FRAMES = 30      # frames of dash travel the learned speed (m/s per unit of speed command) is taken over
LOCATION_SPEED_MIN_CMD = 0.05   # speed command below which a frame doesn't teach the speed (stopped, judging pause)
LOCATION_SPEED_STALE_S = 5.0    # s; a learned speed not taught for this long is stale (LocationObs.speed_mps_per_unit None). Covers a TURN pivot (up to TURN_TIMEOUT_S, nothing taught) between the advance that teaches it and the left turn's diagonal that uses it
LOCATION_BACK_MAX_M = 0.1       # m; a camera fix putting s further back than this in a pass is ignored (the robot only goes forward)
START_MODE = "DRIVE"            # name of a RunMode member
# Side camera (docs/DESIGN.md, Side camera; new mount since 2026-12-01).
# The webcam is mounted on its side; each frame is turned upright first
# (SIDE_ROTATE), so ahead is on the left, the near ground at the bottom.
# Rotated frames are SIDE_SIZE turned: 240 x 320 px, and the regions below
# are in those px. The robot (a blue block and a cable) fills the bottom:
# SIDE_SKIRT, left out of the road mask and the brightness. SIDE_BOX is a
# band through the grass, along the robot: its road fraction ramps up as
# the cross road slides in from the left (ENTRY) and down as the far side's
# grass follows it (EXIT). Chosen 2026-12-08 (P4) on the six new-mount side
# recordings (run_20261201_210216, 210251, 211550, 211613; run_20261208_221845,
# 222210): one ENTRY and one EXIT each, nothing on the straights.
SIDE_CAM_ENABLED = True         # start the side camera if it opens (main.py carries on without it)
SIDE_ROTATE = "ccw"             # "cw", "ccw" or None: how each side frame is turned upright
SIDE_SKIRT = (0, 210, 240, 110) # (x, y, w, h) in rotated px: the robot's own parts (blue block, cable)
SIDE_BOX = (0, 150, 240, 40)    # (x, y, w, h) in rotated px: the band, above the skirt
# MEASURED by tools/calibrate.py side fit --apply (turn step 6; docs/DESIGN.md,
# Side camera calibration): upright side px -> (forward_m, lateral_m) from the
# rear axle, lateral + = right. 2026-12-09, calibration/side_20261209_171647:
# check board 2.9 mm average (5.1 worst); fit boards 3.0-8.7 mm (decision 033).
SIDE_GROUND_H = [
    [-0.019592997, 0.010310099, 2.357947331],
    [-0.000251374, 0.000146859, 5.398602547],
    [0.002061949, 0.115109487, 1.0],
]
# axle_line_x (turn step 7, decision 034; docs/DESIGN.md, Side camera): the
# cross road's yellow line in metres ahead of the rear axle. Dashes are
# color.mask_side_yellow blobs whose ground centre is SIDE_AXLE_BAND_M out
# and whose ground length is DASH_LEN_MIN_M-DASH_LEN_MAX_M. The line is the
# straight line through the most of them (within SIDE_LINE_FIT_TOL_M, at
# least SIDE_LINE_MIN_DASHES distinct dashes), and the reading is their mean
# forward. Further out, other roads' lines are also in view: the most dashes
# in line picks the cross road's own. TUNED 2026-12-09 on
# tapedpass_20261208_230216 and the six side recordings: a reading only at
# the junctions, none on the straights. Checked 2026-12-09 at tape spots
# +10 / +5 / 0 / -5 cm: within 0.6 cm; no reading once the line is 6 cm or
# more behind the axle (out of view).
SIDE_YELLOW_S_MIN = 60          # S; the near dashes are pale (S 75-100), grass blobs 60-75 (dropped by the contrast)
SIDE_YELLOW_HAT_PX = 31         # px; wider than a near dash (about 20 px), so a dash stands out of its ground
SIDE_YELLOW_CONTRAST_V = 60     # V; dashes stand 130+ above the road, pale grass under 40 above the grass round it
SIDE_AXLE_BAND_M = (0.20, 0.70) # m out (lateral) from the robot's centre: past the skirt, short of the floor beyond the mat
SIDE_LINE_FIT_TOL_M = 0.02      # m; a dash within this (forward) of the line is on it
SIDE_LINE_MIN_DASHES = 3        # dashes on the line for a reading (5 fit in the band; 3 when one is hidden or blurred)
SIDE_LINE_MAX_TILT_DEG = 6.0    # deg; a line tilted more is not read (approaches: within 4; pivoting: 5-29, the reading then 8-26 cm out)
SIDE_LINE_COLOUR = (65, 179, 227)  # BGR annotation colour of the dashes used and the reading
# The band's road cut (perception/color.side_v_cut). The webcam keeps its
# own auto exposure, so road V runs 60-133 and grass 155-215 between runs,
# and a whole-view Otsu splits the white floor beyond the mat from the grass
# (false road on 4 of the 6 recordings). So Otsu runs on the band alone:
# two-toned (class means SIDE_TWO_TONE_GAP_V apart or more) -> its cut, and
# the light class is the grass reference; one tone -> road only if darker
# than SIDE_GRASS_REL x that reference (road / grass V is 0.35-0.65).
SIDE_TWO_TONE_GAP_V = 70        # V; TUNED 2026-12-08 (P4): 50 and 60 left a false edge on one recording each
SIDE_GRASS_REL = 0.75           # TUNED 2026-12-08 (P4): 0.75 and 0.8 give the same edges
SIDE_ROAD_MIN_FRAC = 0.6        # road fraction of the band shown and logged as ROAD
SIDE_GRASS_MAX_FRAC = 0.2       # road fraction at or under which it is GRASS; between: mixed
SIDE_EDGE_FRAC = 0.5            # the band's road fraction crossing this is an edge (between frames, interpolated)
# Rear-axle s at the band's edges: ENTRY (rising: the cross road coming
# into the band) and EXIT (falling: the far side's grass coming in). None =
# not measured on this mount: the edge is neither used nor reported, and
# main.py says so at start. MEASURED 2026-12-08 (P4b) with the robot placed
# by hand on tape marks (rear axle, junction centre = 0), the band read live
# at each: ENTRY between -0.275 (0.43 road) and -0.25 (0.53 / 0.54), two
# placements -0.257 / -0.259; EXIT between +0.05 and +0.075, three
# placements +0.066 / +0.090 / +0.086 (median). The robot's own estimate on
# six drives agrees: medians -0.251 / +0.090 (tools/side_fixes.py).
SIDE_EDGES_M = {"ENTRY": -0.258, "EXIT": 0.086}
# On: each measured edge resets s once per pass (the dashes undercount 2-6 cm
# through the junction: truth_1, truth_2). Off: the tracker still reports how
# far off the estimate was at each edge (terminal, loop log, display).
SIDE_FIXES_ENABLED = True
SIDE_FIX_GATE_M = 0.10          # m; an edge further than this from where the estimate puts the robot is ignored (mat seams, shadows)
LOCATION_HISTORY_FRAMES = 30     # front frames of (t, s) kept to find the estimate at a side edge's time (1 s at 30 fps)
SIDE_EDGE_MAX_GAP_S = 0.1       # s; a side edge is used only with front frames this close around it (else the estimate then is unknown)
SIDE_CHECK_OK_CM = 3.0          # cm; a side check off by more is shown amber on the display
# tools/side_fixes.py --tape: the robot held still at tape spots
SIDE_TAPE_STEP_M = 0.10         # m between tape spots
SIDE_TAPE_STILL_M = 0.005       # m; dash odometry moving less than this counts as held still
SIDE_TAPE_HOLD_S = 1.5          # s; held still at least this long is a tape spot
SIDE_CAM_FPS_MIN = 15           # fps; the side webcam gives 19 fps in MJPG
SIDE_ROAD_COLOUR = (90, 90, 90)     # BGR annotation colours of the box: road,
SIDE_GRASS_COLOUR = (80, 185, 63)   # grass,
SIDE_MIXED_COLOUR = (34, 153, 210)  # mixed
VISION_WORKER_ENABLED = False   # False = location and sign work stay in the front camera thread
VISION_STALE_S = 0.5            # s; newest VisionResult older than this -> VISION_STALE
VISION_WAIT_S = 0.2             # s; the worker checks for a stop this often while no frame arrives
VISION_STOP_TIMEOUT_S = 1.0     # s; shutdown waits this long for the worker before terminating it

# ---------------------------------------------------------------- speeds and lane control

CRUISE_SPEED = 0.3              # 0-1; matches APPROACH_SPEED
APPROACH_SPEED = 0.3
CROSS_SPEED = 0.3
REACQUIRE_SPEED = 0.3
KP_LAT = 2.0                    # steer per m
KH = 0.8                        # steer per rad
KD_YAW = 0.004                  # steer per deg/s
STEER_SMOOTH = 0.5              # 0 = none, near 1 = heavy
STEER_MAX = 0.6                 # steer
LANE_STEER_SPEED_RATIO = 0.7    # lane |steer| <= this x speed; below 1 the inner wheel never reverses
LANE_GAIN_SPEED_SCALING = False # scale lateral/heading gains by CRUISE_SPEED / speed; on after tuning in lane_sim
LANE_GAIN_MIN_SPEED = 0.2       # 0-1; speed floor for that scaling
REACQUIRE_CONF = 0.6
REACQUIRE_FRAMES = 5
REACQUIRE_TIMEOUT_S = 5.0       # s of driving in REACQUIRE (judging pauses not counted) -> SAFE_STOP 'lane not reacquired'. Start value (decision 006); measure from the loop log's reacquire_s. Mat 2026-12-08: 0.17 s after a right turn (run_20261208_164141), 1.33 s after CROSS (164259, lane conf hovering near REACQUIRE_CONF)
SPEED_MIN_SCALE = 0.4           # lowest fraction of base speed from low conf or large heading error
SPEED_HEADING_SLOW_RAD = 0.35   # rad (~20 deg); heading error at which speed reaches SPEED_MIN_SCALE
LANE_CONF_WARN = 0.4            # fused lane conf below this -> LANE_CONF_LOW
RECOVER_DEG = 20                # deg off the road's direction (IMU) at which the robot pivots back
RECOVER_TIMEOUT_S = 3.0         # s; SAFE_STOP if the pivot back takes longer
RECOVER_KP = 0.02               # steer per deg for the pivot back (TURN_KP's value until decision 026 gave turns their own)
LANE_SEARCH_TIMEOUT_S = 5.0     # s of the stopped search after the hold (judging pauses not counted) without the lane back -> SAFE_STOP 'lane lost'. START VALUE: the owner's policy (decision 049), not a measurement
SEARCH_HOLD_M = 0.50            # m; SEARCH first holds road_yaw at APPROACH_SPEED this far (timed as the left turn's diagonal: the learned
                                # speed, else TURN_SPEED_FALLBACK_MPS_PER_UNIT), then the stopped search. THE OWNER'S POLICY (decision 059), not a measurement
SEARCH_HOLD_MAX_S = 2.5         # s of driving (judging pauses not counted) the hold lasts at most, if sooner than SEARCH_HOLD_M. THE OWNER'S POLICY
                                # (decision 059), not a measurement: at 0.3, 0.50 m is 1.7-2.1 s, so the distance usually ends it

# ---------------------------------------------------------------- end of the course (decision 041)
# The course ends on a plain black mat: road-coloured, no line, no grass,
# with the room's carpet beyond it. In LANE_FOLLOW, APPROACH, CROSS and
# REACQUIRE (never TURN, never while pivoting back) END_FRONT_FRAMES front
# frames in a row whose far rows (the END_FAR_BANDS farthest FRONT_BANDS)
# look like it (color.end_mat_view) -> FINISHED: hold road_yaw at
# APPROACH_SPEED until END_SIDE_FRAMES side frames in a row read the band as
# road (SIDE_ROAD_MIN_FRAC), then END_EXTRA_M further, then stop. From the
# demo-room recordings of 2026-12-10 (demo_room_end_condition_*, and
# demo_room_left_right_cross_165519 reaching the mat), surveyed against
# every recording: on the black mat the lane rows are 0.000 grass (0.002 on
# the frame the seam passes), at most 0.01% yellow and 0-8% brighter than
# ROAD_V_T_MAX (the carpet's edge coming into the top band). Driving on the
# course they are at least 0.10 grass (0.026-0.25 per recording's least);
# the frames with no grass and no yellow off the end mat are the carpet
# (42-48% bright, a left turn at the mat's edge), the test room's white
# floor (85-98%) and sun glare (100%).
END_GRASS_MAX_FRAC = 0.01       # share of the far rows; TUNED as above
END_YELLOW_MAX_FRAC = 0.001     # share of the far rows; TUNED as above
END_BRIGHT_MAX_FRAC = 0.2       # share of the far rows brighter than ROAD_V_T_MAX; TUNED: mat 0-0.08, carpet 0.42 or more
END_FAR_BANDS = 2               # farthest FRONT_BANDS the cue looks at (1.10-1.29 m ahead). TUNED 2026-12-13 on every recording
                                # (63, sign sets left out): the cue fires about 1.3 s sooner than on all 7 bands on the six that reach
                                # the mat, before the lane falls to false edges (runs 201033 and 231857: conf 0-0.29 for 1.5-2 s before
                                # FINISHED); no other recording has 2 such frames in a row. 1 band: 1.8 s sooner, but 6 frames in a row
                                # on quiz_intersection_20261115_223531
END_FRONT_FRAMES = 5            # front frames in a row (about 5 cm at APPROACH_SPEED). Start value: the mat gives 103-206 frames in a row
END_SIDE_FRAMES = 3             # new side frames in a row with the band at SIDE_ROAD_MIN_FRAC or more. Start value; the mat reads 0.66-1.00
                                # once the robot is on it (the last mat's grass beside the robot reads 0.00-0.12 before). Counted only
                                # after a grass reading (SIDE_GRASS_MAX_FRAC) since the cue: after a turn the junction's road reads as
                                # road too (decision 061)
END_EXTRA_M = 0.10              # m driven on after the side camera reads the mat (the user, 2026-12-13), timed at APPROACH_SPEED as the
                                # left turn's diagonal (learned speed, else TURN_SPEED_FALLBACK_MPS_PER_UNIT)
END_ONTO_MAT_MAX_S = 7.0        # s in FINISHED before the side camera reads the mat -> SAFE_STOP 'end mat not reached'. Start value:
                                # the cue now comes with the mat's near edge about 1.0-1.1 m ahead of the rear axle (END_FAR_BANDS; at
                                # most 0.96 m if it came a band late), so the side reads it after about 1.1-1.2 m (3.8-5.1 s at
                                # 0.235-0.288 m/s). The end mat is about 1.5 m long (user, 2026-12-13): the front (0.33 m ahead of the
                                # axle) leaves it 1.17 m past its near edge, 2.13 m from a cue 0.96 m short; 7.0 s is at most 2.02 m
                                # (0.96 m/s per unit at 0.3), so the robot stays on the mat even if the side never reads it

# ---------------------------------------------------------------- turns and junction crossing

TURN_SPEED = 0.0                # 0 = pivot; above 0 gives an arc
TURN_ANGLE_DEG = 90             # deg
TURN_PIVOT_S_M = -0.08          # m; the advance ends at s >= this. MEASURED 2026-12-05, two left turns on the mat (logs/run_20261205_172233, 172352): at 0.0 the pivot began at estimated s +0.01 / +0.00 with the rear axle 8 cm past the centre (tape) both times, and the front swing knocked over the far-left sign (decision 018).
                                # Rechecked 2026-12-08 with the P4b side edges, two right turns (logs/run_20261208_232729, 232831):
                                # the lane's lateral error at the handoff puts the pivot 0.0 / 1.3 cm before the centre (old edges:
                                # 1.4 / 2.5 cm past, 221734 / 222149), so it stays
TURN_ADVANCE_MAX_S = 4.0        # s from TURN entry; start value: 0.65 m (PAUSE zone to the centre) at the slower measured 0.235 m/s plus a margin (decision 007)
# Left turns in two stages (decision 025): advance to TURN_LEFT_PIVOT1_S_M, pivot to
# road_yaw + TURN_LEFT_PIVOT1_DEG, drive TURN_LEFT_DIAGONAL_M along that heading
# (timed from the learned speed), pivot to road_yaw + TURN_ANGLE_DEG. Right turns
# pivot at TURN_PIVOT_S_M. Decision 039: pivot 1 5 cm later than decision 025's
# -0.26 (the user saw room before the sign) and to 60 deg, so the robot is on
# the new line about 20 cm down the arm instead of about 61 (closed-loop sim).
# Decision 040: pivot 1 2 cm sooner again (22 cm), for the expanded wing.
TURN_LEFT_PIVOT1_S_M = -0.23    # m, estimated s; aims for the axle 22 cm before the new line (tape: 22 cm at -0.23, run_20261209_235939; s jumped 3 cm on a fix there)
TURN_LEFT_PIVOT1_DEG = 60       # deg from road_yaw; pivot 2 turns the last 30 deg
TURN_LEFT_DIAGONAL_M = 0.40     # m along pivot 1's heading, to the new road's centre line: (axle to the line at pivot 1) / sin 30 deg,
                                # sized for 20 cm (decision 039) and kept at 22 cm (decision 040): the turn ends about 2 cm nearer the line
TURN_DIAGONAL_MAX_S = 5.0       # s; a diagonal timed longer than this (implausible speed) -> SAFE_STOP. Nominal 1.4 s at 0.93 m/s per unit, 1.7 s on the fallback
TURN_SPEED_FALLBACK_MPS_PER_UNIT = 0.78   # MEASURED on the mat 2026-11-15 (0.235 m/s at 0.3); the diagonal's speed when no fresh learned one. 2026-12-05 the mat gave 0.92-0.96
TURN_KP = 0.008                 # steer per deg; 0.02 (full steer beyond 50 deg) overshot 3-16 deg on the mat, 2026-12-05 (decision 026)
TURN_MIN_STEER = 0.053          # steer; MEASURED on the floor 2026-11-15, kept over the mat test's 0.077 (decision 032)
TURN_MAX_STEER = 0.3            # steer; the pivot's cap (was 1.0). With TURN_KP 0.008: about 4 deg overshoot, no swing back, on the fitted pivot model (decision 026)
TURN_STALL_DPS = 2.0            # deg/s; a pivot outside TURN_TOL_DEG turning slower than this has stopped (decision 044). Start value: at rest the
                                # gyro reads within 0.2 deg/s; the stalled pivot 1s of 2026-12-10/13 read -0.6 to +0.1
TURN_BREAKAWAY_STEER = 0.2      # steer; the floor for a stopped pivot, to start it again from rest (decision 044). Start value: the lowest step of the
                                # mat steering test (calibration/steer_20261209_001134, from rest) that turned both ways: 0.1 turned one way only, 0.2 at 50-61 deg/s
TURN_TOL_DEG = 3                # deg
TURN_SETTLE_FRAMES = 3          # loops in a row within TURN_TOL_DEG before the pivot is done (start value, decision 017)
TURN_SETTLE_MAX_DPS = 15        # deg/s; and turning slower than this, so a pivot swinging through the band isn't 'settled' (decision 026)
TURN_HANDOFF_DEG = 15           # deg
TURN_HANDOFF_CONF = 0.6         # conf
TURN_FRONT_ASSIST_ENABLED = False   # assist (a), turn step 5: the last pivot may end on the front camera's view of the new line (decision 002); off until course trials compare it
# Assist (b), turn step 8 (decision 035): the advance ends on the side
# camera's view of the cross road's line (SideResult.axle_line_x_m) instead of
# s. A reading counts only within SIDE_FIX_GATE_M of where s puts the line
# (-s); SIDE_AXLE_LINE_FRAMES new side frames in a row at or past the point
# start the pivot: right turns at line <= SIDE_AXLE_LINE_TOL_M, the left
# turn's pivot 1 at line <= TURN_LEFT_PIVOT1_LINE_M + SIDE_LEFT_LINE_LEAD_M
# (decision 039: with pivot 1 at about 20-22 cm the line is in view from +27 cm).
# With no line read this advance (no road on the right), s decides as
# before; with the line read and then lost, s past the usual point by
# SIDE_ASSIST_S_LATE_M ends it.
TURN_SIDE_ASSIST_ENABLED = True     # on since the course trials of 2026-12-09 (decision 035)
SIDE_AXLE_LINE_TOL_M = 0.09     # m; the lead (camera lag, the stop). MEASURED 2026-12-09, tape, right turns: past the lead point by 8.0 / 8.5 cm
                                # at 0.0 (run_20261209_224101 / 224411) and ~9.5 cm at 0.08 (225314, stopped 1-2 cm past); mean ~8.7. 0.09 not run itself
SIDE_AXLE_LINE_FRAMES = 2       # new side frames in a row at or past the point (19 fps: about 1.5 cm at APPROACH_SPEED)
TURN_LEFT_PIVOT1_LINE_M = 0.22  # m, the rear axle to the new road's line at pivot 1 (the user's aim: 0.20 in decision 039, 2 cm sooner for the expanded wing in decision 040)
SIDE_LEFT_LINE_LEAD_M = 0.04    # m; the left pivot 1's lead. MEASURED 2026-12-10, tape: side trigger at 24 cm (readings 23.0, 21.6), axle 19-20 cm
                                # from the line (run_20261210_001750); start value from 235939's s trigger (25.8 cm read, 22 cm tape)
SIDE_ASSIST_S_LATE_M = 0.06     # m of s past the usual pivot point that ends an advance whose line was lost (the estimate's 2-6 cm undercount)
VISION_TURN_STEER = 0.3         # steer
TURN_TIMEOUT_S = 4.0            # s
HOLD_KP = 0.01                  # steer per deg
CROSS_TIMEOUT_S = 6.0           # s of driving (judging pauses not counted); CROSS spans 0.76 m in the quiz (Entering to the end of Exiting), 3.2 s at the 0.235 m/s measured at CROSS_SPEED on 2026-11-15; 1.0 m in DRIVE (from Pause), 4.3 s

# ---------------------------------------------------------------- IMU and road yaw

IMU_I2C_ADDR = 0x28
IMU_YAW_SIGN = -1               # confirmed on the bench: BNO055 heading grows clockwise; -1 makes yaw + = left
IMU_GYRO_SIGN = 1               # confirmed on the bench: gyro z is + counter-clockwise (chip flat, z up)
IMU_MODE_SETTLE_S = 0.05        # s; wait after a mode change (course IMUDevice value)
IMU_JOIN_TIMEOUT_S = 1.0        # s; close() waits this long for the IMU thread to exit
IMU_MAX_RATE_DPS = 300          # deg/s
IMU_MAX_REJECTS = 5             # samples
IMU_DRIFT_SETTLE_S = 0.5        # s; drift_request must be set this long before a window opens
IMU_STILL_S = 2.0               # s; drift window; SETTLE + STILL must be < STOP_HOLD_S
IMU_DRIFT_MAX_DPS = 0.1         # deg/s; bench drift ~0.001 (tools/imu_drift_test.py, motors off and on); higher = bumped
IMU_DRIFT_WARN_DPS = 0.05       # deg/s; above the 0.031 one-step-per-window resolution (1/16 deg / IMU_STILL_S)
IMU_CALIB_WAIT_S = 10           # s
DRIFT_TEST_PRINT_HZ = 10        # Hz; tools/imu_drift_test.py status lines
DRIFT_TEST_SPEED = 0.3          # 0-1; both wheels in --motors mode (robot on a stand)
DRIFT_TEST_SIGN_MIN_DPS = 5.0   # deg/s; both rates above this before their signs are compared
ROAD_YAW_ALPHA = 0.05           # blend per loop
ROAD_YAW_MIN_CONF = 0.7         # conf
ROAD_YAW_MAX_RATE_DPS = 10      # deg/s
ROAD_YAW_STALE_S = 5            # s

# ---------------------------------------------------------------- Sabertooth and motors

SABER_PORT = "/dev/ttyAMA0"     # as in the course Sabertooth example
SABER_BAUD = 9600               # the 2x12's factory baud; changed only by packet command 15, not the DIP switches
SABER_ADDRESS = 128             # 128-135
SABER_TIMEOUT_MS = 200          # auto-stop; sent as 2 x 100 ms (course example value)
SABER_STARTUP_WAIT_S = 2.0      # s; wait after opening the port (course example value)
SABER_READ_TIMEOUT_S = 0.1      # s; pyserial timeout (course example value)
SABER_HW_DEADBAND = 5           # Sabertooth command 17; stored in the controller (course example value)
LEFT_CHANNEL = 2                # confirmed on the bench
RIGHT_CHANNEL = 1               # confirmed on the bench
LEFT_INVERT = True              # confirmed on the bench
RIGHT_INVERT = True             # confirmed on the bench
STEER_GAIN = 1.0
MOTOR_DEADBAND = 0.15           # 0-1; software lift so small commands still move the wheels

# ---------------------------------------------------------------- steering response (tools/steer_test.py)
# MEASURED by the steering test and written there on APPLY. Per-speed values
# are {speed: value} dicts (speed 0-1), interpolated between speeds.
STEER_YAW_DPS_PER_UNIT = {0.0: 327.94, 0.3: 375.1} # MEASURED on the mats 2026-12-09: {speed: deg/s per unit steer}; sim and gain choice
STEER_DEADBAND = 0.063          # MEASURED on the floor 2026-11-15: steer the robot needs before it turns while driving; mix(). Kept over the mat test's 0.092 (decision 032)
STEER_DEADBAND_RAMP = 0.02      # steer over which the deadband lift is blended in (no twitch at 0)
STEER_TRIM = {0.3: 0.0022}      # MEASURED on the mats 2026-12-09: {speed: steer that drives straight}; mix()
MOTOR_DEAD_TIME_S = 0.055       # MEASURED on the mats 2026-12-09: s from command to first movement; sim
MOTOR_LAG_S = 0.08              # MEASURED on the mats 2026-12-09: s, first-order time constant of the yaw response; sim
PIVOT_DPS_PER_UNIT = 400        # FITTED: deg/s per unit steer in a pivot (speed 0); sim. None = STEER_YAW_DPS_PER_UNIT's 0.0 entry
PIVOT_LAG_S = 0.12              # FITTED: s, yaw response lag in a pivot (speed 0); sim
PIVOT_MAX_DPS = 195             # FITTED: deg/s, the pivot's yaw rate where the wheels saturate; sim
# The three above: fitted with the measured dead time (MOTOR_DEAD_TIME_S) to eight
# mat pivots (decision 026): four at TURN_KP 0.02 on 2026-12-05 (logs/run_20261205_172233,
# 172352, 173114, 182123) and four at the 026 gains on 2026-12-08 (run_20261208_155134,
# 155520, 155658, 160226). The gain is above the steering test's 328 (pivots from rest);
# mat pivots start from the advance with the wheels rolling. The model overstates the
# 026 pivots' overshoot (3.5 against 1.7-2.6 deg) and doesn't reproduce the old ones'
# long swing-backs.
CAMERA_LATENCY_S = None         # MEASURED: s from motion to the lane estimate in the loop; sim
SPEED_MPS_PER_UNIT = 0.982      # MEASURED on the mats 2026-12-09: forward m/s per unit of speed command; sim and the steering tools (the robot learns its speed from the dashes)
STEER_TEST_SPEEDS = (0.3,)      # driving speeds tested (speed 0 = pivot is always tested); 0.3 only: the robot drives at 0.3 (CRUISE_SPEED) and the test fits on the mats
STEER_TEST_STEERS = (0.05, 0.1, 0.2, 0.3)  # steer sizes; each is run left then right
STEER_TEST_LEAD_S = 0.7         # s straight before each steer pair (baseline)
STEER_TEST_HOLD_S = 1.2         # s per steer step
STEER_TEST_SETTLE_S = 0.5       # s stopped between pivot steps, at least
STEER_TEST_SETTLED_DPS = 1.0    # deg/s; a stop lasts until the yaw rate stays under this for the baseline window (start value)
STEER_TEST_SETTLE_MAX_S = 3.0   # s; a stop that hasn't settled by then is marked unsettled and its step is dropped (start value)
STEER_TEST_STEADY_S = 0.5       # s at the end of a step averaged as its steady yaw rate
STEER_TEST_STRAIGHT_S = 3.0     # s of each straight run (speed and trim)
STEER_TEST_MOVE_DPS = 5.0       # deg/s; a step turning less than this is inside the deadband
STEER_TEST_TURN_MARGIN = 0.05   # steer added to the pivot deadband for TURN_MIN_STEER
STEER_TEST_ASYM_WARN = 0.15     # left/right gain difference (fraction) worth a warning
STEER_TEST_LATENCY_MAX_S = 0.4  # s; camera latency search range
STEER_TEST_IMU_POLL_HZ = 200    # Hz; the test reads every IMU sample at this rate

# ---------------------------------------------------------------- display and health

UI_ENABLED = True
UI_HZ = 10                      # Hz
UI_IMAGE_EVERY = 3              # loops
DISPLAY_SIZE = (800, 480)       # px; official 7" touch display; checked against pygame at startup
UI_VIEW_STALE_S = 1.0           # s; a kept camera view older than this is greyed out with its age
UI_CHART_S = 5.0                # s; strip chart history (lateral error and steer)
UI_CHART_LAT_M = 0.10           # m; lateral range (+/-) of the strip chart and the lane gauge
UI_CHART_GAP_S = 0.3            # s; strip chart breaks the line across a gap this long
UI_CMD_QUEUE_SIZE = 8           # commands; UI -> main queue (taps, keys, PS5 buttons)
UI_STOP_TIMEOUT_S = 1.0         # s; shutdown waits this long for the display process
UI_START_VIEW = "drive"          # "drive", "camera" or "diagnostic"
UI_FONT = "/usr/share/fonts/truetype/piboto/Piboto-Regular.ttf"
UI_FONT_BOLD = "/usr/share/fonts/truetype/piboto/Piboto-Bold.ttf"
CAM_FPS_MIN = 20                # fps
STATUS_PRINT_S = 1.0            # s; terminal status line interval (until the display exists)
LOOP_LOG_ENABLED = True         # one CSV row per control loop (loop_log.py)
LOOP_LOG_DIR = "logs"            # relative to autonomous/; one file per run
OVERRUN_WINDOW_S = 1.0          # s; overruns counted over this window for LOOP_OVERRUN

# ---------------------------------------------------------------- operator: PS5 controller and audio
# PS5_Controller.control_request key -> name of a UiCommand member (decisions 016, 050).
# START is obeyed in IDLE and SAFE_STOP only; STOP works in every state and locks
# out hand driving until both triggers are released (decision 012). The D-pad picks
# a final station's mode (IDLE only); the intersection quiz is on keys 2 only.
PS5_BUTTONS = {
    "reqCross": "START",
    "reqR1": "STOP",
    "reqTriangle": "RECORD",     # record the run and START it; again: STOP (ends both)
    "reqArrowLeft": "MODE_MANUAL",   # Station 2
    "reqArrowUp": "MODE_LANE",       # Station 3
    "reqArrowRight": "MODE_DRIVE",   # Stations 4 and 5
    "reqArrowDown": "MODE_SIGNS",
    "reqSquare": "MODE_DRIVE_PAUSED",  # Drive with Pauses (decision 057)
    "reqCircle": "OVERRIDE",     # toggle, any state: no 'lane lost' stop, the lost-lane hold uncapped (decision 059)
    "reqOptions": "NEXT_VIEW",
}
# Driving by hand while stopped (IDLE or SAFE_STOP, so in every mode, and all the time
# in Sign Reading): R2 = throttle, L2 = reverse, left stick X = steering, exactly as
# manual/robot_controller.py (manual/manual_drive.py). Autonomous driving ignores them.
MANUAL_DRIVE_ENABLED = True
MANUAL_INPUT_TIMEOUT_S = 0.4    # s; no controller reading this recent -> motors stop at once
# Run recordings (Triangle, r on the screen keyboard, r + Enter in the terminal): front
# camera frames (and side, if running) in the tools/record.py format, so tools/replay.py
# and the tuning tools read them. Frame times match the loop log's t column.
RECORD_DIR = "recordings"       # relative to autonomous/; one folder per recording
RECORD_PNG_LEVEL = 1            # PNG compression 0-9 (1 = fast)
RECORD_QUEUE = 60               # frames buffered per camera before frames are skipped
AUDIO_ENABLED = True
AUDIO_VOLUME = 0.7              # 0-1
AUDIO_DIR = "audio"             # relative to autonomous/; phrases rendered to WAV at start-up
AUDIO_TTS_SCALE = 2.0           # text2wave -scale; as USB_SoundController.play_text_to_speech
AUDIO_RENDER_TIMEOUT_S = 10.0   # s; one phrase's text2wave render at start-up
AUDIO_GAP_S = 0.2               # s; silence between two queued phrases
# Offset recovery phrases, Lane Centering only (decision 053): "Correcting left / right"
# once the fused lane lateral is past OFF_CENTRE_M for OFF_CENTRE_S, then "Centred" once
# it is back within CENTRED_M for CENTRED_S. Only in LANE_FOLLOW outside a junction pass,
# never in SEARCH or the recovery pivot. START VALUES, the owner's choice from the
# recorded spread on straights (settled LANE_FOLLOW at 0.3, 69 logs: |lateral| p95 3.1 cm,
# rows past 4 cm are one-frame glitches of up to 0.23 s); NOT MEASURED as offset starts.
# To measure: Lane Centering, offset starts of 5, 10 and 15 cm left and right, each with
# a recording (Triangle); in the loop log, lateral_err_m over time shows how far and how
# long it is off and when it settles; set the limits so every offset start speaks
# Correcting once and Centred once, and a plain centred start says neither.
# Station 2's F1 sounds (decision 054): while Manual Course is selected and the robot is in
# IDLE, one of F1_FILES at a random moment F1_INTERVAL_S after the last (never the same one
# twice in a row), never over a phrase. The sounds are the owner's own WAVs in AUDIO_DIR/F1_DIR
# (16-bit PCM; nothing is generated, decision 055); one missing is left out, with a message.
# AUDIO_DIR is git-ignored: the WAVs live on the robot only. THE OWNER'S POLICY VALUES.
F1_INTERVAL_S = (8.0, 15.0)     # s; (shortest, longest) from one sound's start to the next
F1_DIR = "f1"                   # subfolder of AUDIO_DIR
F1_FILES = {                    # sound -> its WAV in F1_DIR
    "ENGINE_FLYBY": "engine_flyby.wav",
    "GEAR_UPSHIFTS": "gear_upshifts.wav",
    "WHEEL_GUN": "wheel_gun.wav",
    "BOX_BOX": "box_box.wav",
    "START_LIGHTS": "start_lights.wav",
}
F1_VOLUME = 0.7                 # 0-1, the player's volume for these (phrases: AUDIO_VOLUME); to set by ear
OFF_CENTRE_M = 0.05             # m; START VALUE
OFF_CENTRE_S = 0.3              # s; START VALUE
CENTRED_M = 0.025               # m; START VALUE
CENTRED_S = 0.5                 # s; START VALUE
MODE_LABELS = {                 # RunMode name -> banner on every view
    "DRIVE": "Drive",
    "QUIZ_INTERSECTION": "Intersection Detection",
    "QUIZ_SIGNS": "Sign Reading",
    "MANUAL_COURSE": "Manual Course",
    "LANE_CENTRE": "Lane Centering",
    "DRIVE_PAUSED": "Drive with Pauses",
}
SIGN_PHRASES = {                # SignType name -> label shown and spoken
    "LEFT": "Left",
    "RIGHT": "Right",
    "STRAIGHT": "Straight",
    "PAUSE": "Pause",
}
ZONE_PHRASES = {                # Zone name -> label shown and spoken
    "READ_SIGN": "Read the sign",
    "PAUSE": "Pause zone",
    "ENTERING": "Entering intersection",
    "TURN": "Turn zone",
    "EXITING": "Exiting intersection",
    "CONTINUE": "Continue travel",
}
ZONE_STRIP_LABELS = {           # Zone name -> its cell in the banner's zone strip (decision 052)
    "READ_SIGN": "Read",
    "PAUSE": "Pause",
    "ENTERING": "Enter",
    "TURN": "Turn",
    "EXITING": "Exit",
    "CONTINUE": "Cont.",
}
DRIVE_SPOKEN_ZONES = {          # Zone name -> spoken in DRIVE; the rest are silent (every zone is still shown,
    "ENTERING": "Entering",     # with ZONE_PHRASES). The owner's policy: these two zones (decision 052), without
    "EXITING": "Exiting",       # "intersection" (decision 060). Other modes speak ZONE_PHRASES
}
LANE_CENTRE_SPOKEN_ZONES = ()   # Zone names spoken in Lane Centering: none (every zone is still shown);
                                # the owner's policy, decision 058
DRIVE_SILENT_STATES = ("LANE_FOLLOW_FROM_REACQUIRE",)   # STATE_PHRASES keys not spoken in DRIVE
                                # or DRIVE_PAUSED (the owner's policy, decisions 056, 057); LANE_CENTRE still speaks them
STATE_PHRASES = {               # spoken on a state change (decisions 041, 045): the most specific key of TURN_LEFT /
                                # TURN_RIGHT, <state>_FROM_<last state>, <state>; RECOVERING as the pivot back starts.
                                # DRIVE_MODES only, except SAFE_STOP and FINISHED (ui/announcer.py)
    "FINISHED": "End of the course",
    "STOP_HOLD": "Pausing",
    "TURN_LEFT": "Turning left",
    "TURN_RIGHT": "Turning right",
    "CROSS": "Going straight",
    "CROSS_FROM_STOP_HOLD": "Continuing",
    "REACQUIRE_FROM_TURN": "Turn complete",
    "LANE_FOLLOW_FROM_REACQUIRE": "Lane reacquired",
    "SEARCH": "Lane lost, holding heading",   # entering SEARCH: the hold (decision 059)
    "SEARCH_PIVOT": "Searching for the lane", # the hold ended without the lane: the stopped search
    "LANE_FOLLOW_FROM_SEARCH": "Lane found",
    "RECOVERING": "Recovering to centre",
    "CORRECTING_LEFT": "Correcting left",    # Lane Centering's offset phrases (decision 053):
    "CORRECTING_RIGHT": "Correcting right",  # the way it steers back (right of the line -> left)
    "CENTRED": "Centred",
    "SAFE_STOP": "Safe stop",       # a reason with no STOP_REASON_PHRASES entry
    "OVERRIDE_ON": "Override on",   # the override switched (decision 059), every mode
    "OVERRIDE_OFF": "Override off",
}
STOP_REASON_PHRASES = {         # SAFE_STOP reason (Behaviour.stop_reason) -> spoken on entering it, every mode
    "motor serial error": "Safe stop, motor error",
    "IMU invalid": "Safe stop, I M U invalid",
    "IMU data stale": "Safe stop, I M U data stale",
    "lane lost": "Safe stop, lane lost",
    "could not turn back to the road": "Safe stop, could not turn back to the road",
    "no road direction": "Safe stop, no road direction",
    "junction position lost": "Safe stop, junction position lost",
    "advance did not reach the junction centre": "Safe stop, junction centre not reached",
    "first pivot timeout": "Safe stop, first pivot timeout",
    "turn timeout": "Safe stop, turn timeout",
    "diagonal over its time limit": "Safe stop, diagonal too long",
    "wrong branch": "Safe stop, wrong branch",
    "lane not reacquired": "Safe stop, lane not reacquired",
    "end mat not reached": "Safe stop, end mat not reached",
}

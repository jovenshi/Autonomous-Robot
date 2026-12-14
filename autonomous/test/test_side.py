"""Side camera (docs/DESIGN.md, Side camera): the band, its edges as fixes
in the LocationTracker, the measuring tool and the wiring in main. Real
side frames from the new mount (run_20261201_210216 straight through a
junction, run_20261208_221845 on its approach; tape_line_*: the robot
placed with the cross line at taped distances) and synthetic ones; no
camera needed."""
import os
import sys
import threading

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
import main  # noqa: E402
from estimation.health import check_health  # noqa: E402
from estimation.location import LocationTracker  # noqa: E402
from estimation.location import band_edge  # noqa: E402
from perception.side_surface import axle_line_x, classify_surface, process_side_frame  # noqa: E402
from robot_types import (AnnotationKind, Frame, HealthWarning, LocationEvidence,  # noqa: E402
                         SideResult, Surface)
from test_intersection_quiz import make_quiz_system  # noqa: E402
from test_location import cfg_with, junction_scene  # noqa: E402

SIDE_DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "side")
H, W = config.SIDE_SIZE                     # the upright frame: the webcam's turned
GRASS_BGR, ROAD_BGR = (150, 175, 160), (75, 65, 60)   # V 175 and 75, as on the new mount
GRASS_V = 175.0


def upright_side_image(road_frac):
    # An upright side frame of grass whose SIDE_BOX is road_frac road (the
    # left part: ahead), the bright floor beyond the mat along the top and
    # the robot's blue block in the skirt.
    img = np.empty((H, W, 3), np.uint8)
    img[:] = GRASS_BGR
    x, y, w, h = config.SIDE_BOX
    img[y:y + h, x:x + int(round(w * road_frac))] = ROAD_BGR
    img[:40] = (230, 230, 235)
    sx, sy, sw, sh = config.SIDE_SKIRT
    img[sy:sy + sh, sx:sx + sw] = (200, 40, 20)
    return img


def side_image(road_frac):
    # The same as the webcam gives it (on its side).
    return cv2.rotate(upright_side_image(road_frac), cv2.ROTATE_90_CLOCKWISE)


def road_mask(road_frac, grass_v=GRASS_V):
    from perception.color import make_side_masks
    return make_side_masks(upright_side_image(road_frac), config, grass_v)[0]


# ---------------------------------------------------------------- surface box

@pytest.mark.parametrize("frac,surface", [(0.0, Surface.GRASS), (0.15, Surface.GRASS),
                                          (0.4, None), (0.7, Surface.ROAD), (1.0, Surface.ROAD)])
def test_box_is_classed_by_its_road_fraction(frac, surface):
    got, measured = classify_surface(road_mask(frac), config)
    assert got == surface and measured == pytest.approx(frac, abs=0.03)


def test_frame_is_turned_upright_and_the_skirt_greyed():
    result = process_side_frame(Frame(side_image(0.5), 1.0, 7, "side"), config, GRASS_V)
    assert result.view.shape == (H, W, 3)
    sx, sy, sw, sh = config.SIDE_SKIRT
    skirt = result.view[sy:sy + sh, sx:sx + sw]
    assert (skirt[..., 0] == skirt[..., 1]).all() and (skirt[..., 1] == skirt[..., 2]).all()
    assert result.road_frac == pytest.approx(0.5, abs=0.01)


def test_skirt_is_never_road_and_left_out_of_the_brightness():
    from perception.color import make_side_masks
    img = upright_side_image(0.0)
    sx, sy, sw, sh = config.SIDE_SKIRT
    img[sy:sy + sh, sx:sx + sw] = (20, 20, 20)                 # a dark cable over the skirt
    road, mean_v, _ = make_side_masks(img, config, GRASS_V)
    assert not road[sy:sy + sh, sx:sx + sw].any()
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    assert mean_v == pytest.approx(hsv[:sy, :, 2].mean(), abs=0.5)


def test_band_cut_follows_the_grass_not_the_whole_view():
    # The white floor beyond the mat makes the whole view two-toned; a dull
    # one-tone band of grass stays grass, and road far darker than the
    # remembered grass is road.
    from perception.color import side_v_cut
    grass = np.full((40, 240), 150, np.uint8)
    cut, ref = side_v_cut(grass, GRASS_V, config)
    assert cut == int(config.SIDE_GRASS_REL * GRASS_V) and ref == 150.0   # grass, reference follows
    road = np.full((40, 240), 75, np.uint8)
    cut, ref = side_v_cut(road, ref, config)
    assert 75 <= cut and ref == 150.0                                    # road, reference kept
    half = np.hstack([np.full((40, 120), 75, np.uint8), np.full((40, 120), 170, np.uint8)])
    cut, ref = side_v_cut(half, None, config)
    assert 75 <= cut < 170 and ref == 170.0                              # two-toned: Otsu
    cut, ref = side_v_cut(grass, None, config)                           # first frame
    assert ref == 150.0 and cut < 150


# New-mount frames, each read on its own (no grass reference yet).
@pytest.mark.parametrize("name,surface,frac", [
    ("newmount_d1a_000311.jpg", Surface.GRASS, 0.00),    # s -1.00: grass across the band
    ("newmount_d1a_000385.jpg", None, 0.30),             # -0.30: the cross road coming in
    ("newmount_d1a_000393.jpg", Surface.ROAD, 0.67),     # -0.24: past ENTRY
    ("newmount_d1a_000411.jpg", Surface.ROAD, 0.92),     # -0.04: the cross road
    ("newmount_d1a_000437.jpg", Surface.GRASS, 0.00),    # +0.29: past EXIT
    ("newmount_r1_001400.jpg", Surface.GRASS, 0.02),     # -0.85: white floor beyond the mat
    ("newmount_r1_001404.jpg", Surface.GRASS, 0.02),     # -0.79: and a mat seam
])
def test_real_side_frames(name, surface, frac):
    frame = Frame(cv2.imread(os.path.join(SIDE_DATA, name)), 1.0, 7, "side")
    result = process_side_frame(frame, config)
    assert result.surface == surface and result.road_frac == pytest.approx(frac, abs=0.03)
    assert (result.t, result.seq) == (1.0, 7)
    kinds = [a.kind for a in result.annotations]
    assert kinds[:2] == [AnnotationKind.RECT, AnnotationKind.TEXT]
    assert all(a.cam_id == "side" for a in result.annotations)


@pytest.mark.parametrize("name,line_x", [
    ("newmount_d1a_000311.jpg", None),    # s -1.00: no cross road
    ("newmount_d1a_000385.jpg", 0.30),    # the run's own estimate of where the line is (s, negated)
    ("newmount_d1a_000393.jpg", 0.24),
    ("newmount_d1a_000411.jpg", 0.04),
    ("newmount_d1a_000437.jpg", None),    # +0.29: the line is behind the view
    ("newmount_r1_001400.jpg", None),     # floor beyond the mat
    ("newmount_r1_001404.jpg", None),     # and a mat seam
])
def test_axle_line_on_real_side_frames(name, line_x):
    # The run's estimate undercounts by 2-6 cm through the junction, so the
    # line is truly 2-6 cm nearer than it puts it (1 cm allowed either side).
    result = process_side_frame(Frame(cv2.imread(os.path.join(SIDE_DATA, name)), 1.0, 7, "side"), config)
    if line_x is None:
        assert result.axle_line_x_m is None
    else:
        assert line_x - 0.07 <= result.axle_line_x_m <= line_x + 0.01


# ---------------------------------------------------------------- axle_line_x (synthetic)

PALE_DASH_BGR = (120, 215, 230)        # H 26, S 122, V 230: a washed-out near dash
DASH_PERIOD_M, DASH_LONG_M, DASH_WIDE_M = 0.115, 0.05, 0.0125


def to_px(ground):
    # (forward_m, lateral_m) points -> upright side px, through SIDE_GROUND_H.
    inv = np.linalg.inv(np.asarray(config.SIDE_GROUND_H, np.float64))
    pts = np.asarray(ground, np.float64).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(pts, inv).reshape(-1, 2)


def fill_ground(img, corners, bgr):
    cv2.fillPoly(img, [np.round(to_px(corners)).astype(np.int32)], bgr)


def line_image(line_x, slope=0.0, first_m=0.21, count=5):
    # An upright side frame of grass with the cross road at line_x ahead of
    # the rear axle (forward = line_x + slope * lateral) and its dashes from
    # first_m out, count of them.
    img = upright_side_image(0.0)
    at = lambda lat: line_x + slope * lat   # noqa: E731
    fill_ground(img, [(at(0.1) - 0.15, 0.1), (at(0.1) + 0.15, 0.1),
                      (at(1.0) + 0.15, 1.0), (at(1.0) - 0.15, 1.0)], ROAD_BGR)
    for k in range(count):
        near = first_m + k * DASH_PERIOD_M
        far = near + DASH_LONG_M
        half = DASH_WIDE_M / 2
        fill_ground(img, [(at(near) - half, near), (at(near) + half, near),
                          (at(far) + half, far), (at(far) - half, far)], PALE_DASH_BGR)
    sx, sy, sw, sh = config.SIDE_SKIRT
    img[sy:sy + sh, sx:sx + sw] = (200, 40, 20)
    return img


@pytest.mark.parametrize("line_x", [-0.10, 0.0, 0.05, 0.20])
def test_axle_line_is_read_where_the_line_is(line_x):
    got, notes = axle_line_x(line_image(line_x), config)
    assert got == pytest.approx(line_x, abs=0.005)
    assert notes[-1].kind == AnnotationKind.TEXT and notes[-1].cam_id == "side"


def test_axle_line_is_the_mean_of_its_dashes_when_the_robot_is_not_square():
    # Read where the dashes are, not carried in to lateral 0 (decision 034).
    got, notes = axle_line_x(line_image(0.03, slope=0.05), config)
    used = [n.pts[0] for n in notes if n.kind == AnnotationKind.POINT]
    lateral = np.array([0.21 + k * DASH_PERIOD_M + DASH_LONG_M / 2 for k in range(5)])
    assert len(used) == 5
    assert got == pytest.approx(0.03 + 0.05 * lateral.mean(), abs=0.005)


def test_tilted_line_is_not_read():
    # The robot pivoting: the cross line well off square to it.
    assert axle_line_x(line_image(0.03, slope=0.2), config) == (None, ())


def test_grass_specks_close_together_are_not_a_line():
    # Three blobs in line but 6 cm apart (a pale grass edge) against a line
    # of three dashes: blobs closer than a dash is long are one dash.
    img = line_image(0.10, first_m=0.21 + DASH_PERIOD_M, count=3)
    for near in (0.30, 0.36, 0.42):
        fill_ground(img, [(-0.05, near), (-0.0375, near), (-0.0375, near + 0.02), (-0.05, near + 0.02)],
                      PALE_DASH_BGR)
    got, _ = axle_line_x(img, config)
    assert got == pytest.approx(0.10, abs=0.005)


@pytest.mark.parametrize("name,tape", [
    ("tape_line_p10.0cm.jpg", 0.10), ("tape_line_p05.0cm.jpg", 0.05),
    ("tape_line_p00.0cm.jpg", 0.0), ("tape_line_m05.0cm.jpg", -0.05),
    ("tape_line_m10.0cm.jpg", None),       # 10 cm behind: out of view
])
def test_axle_line_at_tape_spots(name, tape):
    # The robot placed by hand, square on its road, the cross line's centre
    # at a taped distance ahead of the rear axle (2026-12-09). Step 7's done
    # criterion: within 1 cm.
    frame = Frame(cv2.imread(os.path.join(SIDE_DATA, name)), 1.0, 7, "side")
    got = process_side_frame(frame, config).axle_line_x_m
    if tape is None:
        assert got is None
    else:
        assert got == pytest.approx(tape, abs=0.01)


def test_axle_line_needs_enough_dashes_in_line():
    assert axle_line_x(upright_side_image(0.0), config) == (None, ())
    got, _ = axle_line_x(line_image(0.05, count=2), config)
    assert got is None


def test_axle_line_needs_the_side_ground_fit():
    assert axle_line_x(line_image(0.05), cfg_with(SIDE_GROUND_H=None)) == (None, ())


def test_most_dashes_in_line_win_over_a_far_road():
    # A second road's dashes further out (2 of them, off the cross line).
    img = line_image(0.05)
    for near in (0.50, 0.615):
        fill_ground(img, [(0.30, near), (0.3125, near), (0.3125, near + 0.05), (0.30, near + 0.05)],
                    PALE_DASH_BGR)
    got, notes = axle_line_x(img, config)
    assert got == pytest.approx(0.05, abs=0.005)
    assert sum(n.kind == AnnotationKind.POINT for n in notes) == 5


def test_pale_grass_is_not_a_dash():
    # Grass of the dashes' hue and S 70, no brighter than the grass round it.
    from perception.color import mask_side_yellow
    img = upright_side_image(0.0)
    img[60:200] = (130, 160, 165)                       # H 26, S 54-ish; pale grass
    img[100:140, 40:120] = (115, 160, 165)              # H 26, S 77, V 165: a paler patch
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    assert hsv[120, 80, 1] >= config.SIDE_YELLOW_S_MIN
    assert not mask_side_yellow(hsv, config).any()


def test_side_result_carries_the_axle_line():
    image = cv2.rotate(line_image(0.10), cv2.ROTATE_90_CLOCKWISE)
    result = process_side_frame(Frame(image, 1.0, 7, "side"), config, GRASS_V)
    assert result.axle_line_x_m == pytest.approx(0.10, abs=0.005)
    assert any(a.kind == AnnotationKind.POINT for a in result.annotations)


# ---------------------------------------------------------------- band edges

def test_band_edge_is_interpolated_between_frames():
    assert band_edge((1.0, 0.2), (1.1, 0.4), config) is None
    name, t = band_edge((1.0, 0.3), (1.1, 0.7), config)
    assert name == "ENTRY" and t == pytest.approx(1.05)
    name, t = band_edge((2.0, 0.9), (2.1, 0.4), config)
    assert name == "EXIT" and t == pytest.approx(2.08)


# ---------------------------------------------------------------- tracker

MEASURED = cfg_with(SIDE_EDGES_M={"ENTRY": -0.25, "EXIT": 0.12})   # example values
UNMEASURED = cfg_with(SIDE_EDGES_M={"ENTRY": None, "EXIT": None})
OFF = cfg_with(SIDE_FIXES_ENABLED=False, SIDE_EDGES_M=MEASURED.SIDE_EDGES_M)
ENTRY, EXIT = MEASURED.SIDE_EDGES_M["ENTRY"], MEASURED.SIDE_EDGES_M["EXIT"]
STEP = 0.01                                   # m per front frame, 0.1 s apart


def side(frac, seq, t):
    surface = Surface.ROAD if frac >= 0.6 else Surface.GRASS if frac <= 0.2 else None
    return SideResult(np.zeros((2, 2, 3), np.uint8), 100.0, t, seq, surface, (), frac)


def ev(cross=None, seq=1, dashes=(), t=0.0):
    return LocationEvidence(cross, None, (), t, seq, tuple(dashes))


def drive_through(cfg, true_start, est_start, edge_at, frac_after, steps):
    # A pass begun on the crossing line at est_start while the robot is
    # really at true_start; both then move STEP per front frame (dash
    # travel). A side frame halfway between front frames turns the band's
    # road fraction to frac_after once the true s passes edge_at.
    # Returns the tracker and the true s at the end.
    tracker, seq, t = LocationTracker(cfg), 0, 0.0
    dashes = [0.70 + 0.115 * i for i in range(4)]
    for _ in range(cfg.LOCATION_START_FRAMES):
        seq += 1
        tracker.update(ev(cross=-est_start, seq=seq, t=t, dashes=dashes), 0.0, t)
    true, frac = true_start, 1.0 - frac_after
    for i in range(steps):
        seq, t, true = seq + 1, t + 0.1, true + STEP
        dashes = [d - STEP for d in dashes]
        if dashes[0] < 0.66:
            dashes = dashes[1:] + [dashes[-1] + 0.115]
        tracker.update(ev(seq=seq, t=t, dashes=dashes), 0.0, t)
        if true + STEP / 2 >= edge_at:
            frac = frac_after
        tracker.update(None, 0.0, t + 0.05, None, side(frac, seq, t + 0.05))
    return tracker, true


def test_entry_edge_corrects_a_lagging_estimate():
    # The estimate 4 cm behind: at ENTRY it is set right, then follows.
    tracker, true = drive_through(MEASURED, ENTRY - 0.10, ENTRY - 0.14, ENTRY, 0.9, 15)
    obs = tracker.get()
    assert obs.source in ("side", "dashes")
    assert -obs.dist_to_centre_m == pytest.approx(true, abs=0.006)
    assert (obs.side_edge, round(obs.side_error_m, 2)) == ("ENTRY", 0.04)


def test_exit_edge_corrects_and_is_measured_once():
    tracker, true = drive_through(MEASURED, EXIT - 0.10, EXIT - 0.15, EXIT, 0.1, 15)
    obs = tracker.get()
    assert -obs.dist_to_centre_m == pytest.approx(true, abs=0.006)
    assert obs.side_edge == "EXIT" and obs.side_error_m == pytest.approx(0.05, abs=0.006)


def test_fixes_off_only_report_the_error():
    tracker, true = drive_through(OFF, ENTRY - 0.10, ENTRY - 0.14, ENTRY, 0.9, 15)
    obs = tracker.get()
    assert -obs.dist_to_centre_m == pytest.approx(true - 0.04, abs=0.006)   # still 4 cm behind
    assert obs.source == "dashes" and obs.side_error_m == pytest.approx(0.04, abs=0.006)


def test_edge_far_from_the_estimate_is_ignored():
    # A seam or shadow crossing the band 0.3 m before the corner.
    tracker, _ = drive_through(MEASURED, ENTRY - 0.40, ENTRY - 0.40, ENTRY - 0.30, 0.9, 15)
    obs = tracker.get()
    assert obs.side_edge == "" and obs.side_error_m is None and obs.source == "dashes"


def test_unmeasured_edges_are_neither_used_nor_reported():
    tracker, true = drive_through(UNMEASURED, ENTRY - 0.10, ENTRY - 0.14, ENTRY, 0.9, 15)
    obs = tracker.get()
    assert obs.side_edge == "" and obs.side_error_m is None
    assert -obs.dist_to_centre_m == pytest.approx(true - 0.04, abs=0.006)   # not corrected
    assert main.unmeasured_side_edges(UNMEASURED) == ["ENTRY", "EXIT"]
    assert main.unmeasured_side_edges(config) == []                       # P4b measured them


def test_no_edge_without_a_pass_or_with_repeated_frames():
    tracker = LocationTracker(config)
    tracker.update(None, 0.0, 0.0, None, side(0.1, 1, 0.0))
    obs = tracker.update(None, 0.0, 0.1, None, side(0.9, 2, 0.1))
    assert obs.dist_to_centre_m is None and tracker.side_edge == ""
    tracker.update(None, 0.0, 0.2, None, side(0.9, 2, 0.1))         # same frame again
    assert tracker.side_edge == ""


# ---------------------------------------------------------------- measuring tool

def make_two_camera_recording(path):
    # Pushed from 1.6 m before the centre to 0.4 m past it at 0.1 m/s,
    # held 2 s at every 0.1 m; the band is road between ENTRY and EXIT,
    # with a short dark band at -0.45 (a seam).
    from tools.recording import RecordingWriter
    front, side_w = RecordingWriter(str(path), 1, 900), RecordingWriter(str(path / "side"), 1, 900)
    front.start({"camera": "front"})
    side_w.start({"camera": "side"})
    t, i, s = 100.0, 0, -1.6
    while s < 0.4:
        hold = abs(s * 10 - round(s * 10)) < 1e-6
        for _ in range(20 if hold else 1):
            i, t = i + 1, t + 0.1
            front.submit(Frame(junction_scene(s), t, i, "front"))
            road = 1.0 if ENTRY <= s < EXIT or -0.46 <= s < -0.43 else 0.0
            side_w.submit(Frame(side_image(road), t + 0.05, i, "side"))
        s = round(s + 0.01, 2)
    front.close()
    side_w.close()


def test_side_fixes_tool_measures_the_edges(tmp_path):
    from tools import side_fixes
    rec = tmp_path / "junction_side"
    make_two_camera_recording(rec)
    track = side_fixes.tape_track(str(rec), config, -1.6 + 0.0)
    assert track[1][0] == pytest.approx(-1.6) and track[1][-1] == pytest.approx(0.3, abs=0.11)
    edges = side_fixes.side_edges(str(rec), track, config, str(tmp_path / "out"))
    names = [name for name, _ in edges]
    assert names == ["ENTRY", "EXIT", "ENTRY", "EXIT"]          # the seam, then the cross road
    found = side_fixes.near_expected(edges, MEASURED)
    assert found["ENTRY"][0] == pytest.approx(ENTRY, abs=0.02)
    assert found["EXIT"][0] == pytest.approx(EXIT, abs=0.02)
    lines = side_fixes.summary_lines([found], MEASURED)
    assert lines[0].startswith("ENTRY: median") and lines[1].startswith("EXIT: median")
    every = side_fixes.near_expected(edges, UNMEASURED)          # not measured: every edge
    assert len(every["ENTRY"]) == 2 and len(every["EXIT"]) == 2
    assert side_fixes.summary_lines([every], UNMEASURED)[0].endswith("SIDE_EDGES_M has not measured")
    assert len(os.listdir(tmp_path / "out")) > 100


# ---------------------------------------------------------------- main

def test_side_camera_is_optional(monkeypatch, capsys):
    assert main._build_side_camera(cfg_with(SIDE_CAM_ENABLED=False), None) is None

    def fails(self):
        raise RuntimeError("Cannot open webcam")
    monkeypatch.setattr(main.CameraStream, "start", fails)
    assert main._build_side_camera(config, None) is None
    assert "side camera did not start" in capsys.readouterr().out


class FakeSideCam:
    def __init__(self, rate):
        self.rate, self.stopped = rate, False

    def fps(self):
        return self.rate

    def stop(self):
        self.stopped = True


def test_control_loop_uses_the_side_camera(tmp_path):
    from loop_log import LoopLog
    sys_ = make_quiz_system()
    sys_.side_cam = FakeSideCam(19.0)
    from dataclasses import replace
    shown = replace(side(1.0, 1, 1.0), axle_line_x_m=0.05)
    sys_.side_slot.set(shown)
    sys_.loop_log = LoopLog(str(tmp_path), config)
    seen = []
    step = sys_.behaviour.step
    sys_.behaviour.step = lambda front, side_result, *a, **k: seen.append(side_result) or step(front, side_result, *a, **k)
    main.control_step(sys_, 1.0)
    assert seen == [shown]                                    # assist (b) reads it in TURN
    assert main._fps(sys_) == {"front": 30.0, "side": 19.0}
    sys_.loop_log.close()
    with open(sys_.loop_log.path) as f:
        # no edge yet, no stop reason, not in REACQUIRE; the line
        from loop_log import COLUMNS
        row = dict(zip(COLUMNS, f.read().splitlines()[-1].split(",")))
        tail = COLUMNS[COLUMNS.index("side_surface"):COLUMNS.index("axle_line_x_m") + 1]
        assert [row[c] for c in tail] == ["ROAD", "", "", "", "", "0.05"]
    main.shutdown(sys_)
    assert sys_.side_cam.stopped


def test_side_check_is_printed_once_per_edge(capsys):
    from robot_types import LocationObs, Zone
    sys_ = make_quiz_system()
    loc = LocationObs(Zone.TURN, True, True, 0.2, 1.0, "side", 0.0,
                      side_edge="ENTRY", side_error_m=0.042)
    main._report_side_check(sys_, loc)
    main._report_side_check(sys_, loc)
    out = capsys.readouterr().out.splitlines()
    assert out == ["Side camera ENTRY edge: estimate was 4.2 cm behind (corrected)"]


def test_quiz_panel_shows_the_side_check():
    from robot_types import LocationObs, Zone
    from test_ui import bare_packet
    from ui.panels import quiz_rows
    loc = LocationObs(Zone.TURN, True, True, 0.2, 1.0, "side", 0.0,
                      side_edge="EXIT", side_error_m=-0.051)
    rows = dict((label, value) for label, value, _ in quiz_rows(bare_packet(location=loc), config))
    assert rows["side check"] == "exit -5.1 cm"


def test_side_camera_fps_has_its_own_minimum():
    args = (None, None, None, None, None)
    ok = {"front": 30.0, "side": config.SIDE_CAM_FPS_MIN + 1}
    low = {"front": 30.0, "side": config.SIDE_CAM_FPS_MIN - 1}
    assert HealthWarning.CAM_FPS_LOW not in check_health(*args, ok, 0, False, 0.0, config)
    assert HealthWarning.CAM_FPS_LOW in check_health(*args, low, 0, False, 0.0, config)


def test_display_draws_the_side_box():
    from test_ui import bare_packet, screen_at
    screen, _ = screen_at(1.0)
    result = process_side_frame(Frame(side_image(1.0), 1.0, 3, "side"), config)
    screen.update(bare_packet(side=result))
    img = screen.draw(screen.packet, "camera")
    assert img.shape == (config.DISPLAY_SIZE[1], config.DISPLAY_SIZE[0], 3)


def test_edge_during_a_front_camera_stall_is_ignored():
    # straight_3: the front frames stop for 3 s; an edge then can't be
    # matched to the estimate, so it neither corrects nor reports.
    tracker, seq = LocationTracker(MEASURED), 0
    dashes = [0.70 + 0.115 * i for i in range(4)]
    for i in range(config.LOCATION_START_FRAMES + 3):
        seq += 1
        tracker.update(ev(cross=-(EXIT - 0.05), seq=seq, t=i * 0.1, dashes=dashes), 0.0, i * 0.1)
    t = seq * 0.1 + 3.0                                        # long after the last front frame
    tracker.update(None, 0.0, t, None, side(0.9, 1, t))
    obs = tracker.update(None, 0.0, t + 0.05, None, side(0.1, 2, t + 0.05))
    assert obs.side_edge == "" and -obs.dist_to_centre_m == pytest.approx(EXIT - 0.05)

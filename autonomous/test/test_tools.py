"""Tests for tools/: recording, record, tune_colors, replay, imu_drift_test,
weave_report (calibrate: test_calibrate.py).
No camera, no windows, no motors.

Run from the autonomous/ folder:  python -m pytest test
"""
import math
import os
import sys
import threading
import time

import cv2
import numpy as np
import pytest

# Let `python test/<file>.py` find modules in autonomous/.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from robot_types import Frame
from test_perception import BANDS, CX, H, ROAD, W, scene
from tools import config_writer, record, replay, tune_colors
from tools.recording import RecordingWriter, iter_frames, read_index, read_meta


@pytest.fixture(autouse=True)
def lane_config(monkeypatch):
    monkeypatch.setattr(config, "FRONT_LANE_SIZE", (W, H))


def make_recording(path, offsets_px, dt=1 / 30):
    writer = RecordingWriter(str(path), png_level=1, queue_size=100)
    writer.start({"camera": "front"})
    for i, off in enumerate(offsets_px):
        img = cv2.resize(scene(line_x=lambda y, o=off: CX + o), (640, 480),
                         interpolation=cv2.INTER_NEAREST)
        writer.submit(Frame(img, 10.0 + i * dt, i + 1, "front"), 8000, 2.0)
    writer.close()
    return writer


# ---------------------------------------------------------------- recording

def test_recording_round_trip_is_lossless(tmp_path):
    rec = tmp_path / "rec"
    writer = make_recording(rec, [0, 10, 20])
    assert writer.saved == 3 and writer.dropped == 0
    rows = read_index(str(rec))
    assert [r["seq"] for r in rows] == ["1", "2", "3"] and rows[0]["exposure_us"] == "8000"
    frames = list(iter_frames(str(rec)))
    expected = cv2.resize(scene(line_x=lambda y: CX + 10), (640, 480),
                          interpolation=cv2.INTER_NEAREST)
    assert np.array_equal(frames[1].image, expected)
    assert frames[2].t == pytest.approx(10.0 + 2 / 30) and frames[2].seq == 3
    assert read_meta(str(rec)) == {"camera": "front"}


def test_writer_skips_when_queue_full(tmp_path):
    writer = RecordingWriter(str(tmp_path / "rec"), 1, queue_size=1)
    frame = Frame(np.zeros((4, 4, 3), np.uint8), 0.0, 1, "front")
    assert writer.submit(frame) and not writer.submit(frame)
    assert writer.dropped == 1


def test_existing_folder_is_not_overwritten(tmp_path):
    with pytest.raises(FileExistsError):
        RecordingWriter(str(tmp_path), 1, 10).start({})


# ---------------------------------------------------------------- record

class FakeCsi:
    def __init__(self, cam_num, size, cfg):
        self.n = 0

    def open(self):
        pass

    def read(self):
        time.sleep(0.005)
        self.n += 1
        return np.full((480, 640, 3), self.n % 255, np.uint8)

    def get_exposure(self):
        return 9000, 1.5

    def close(self):
        pass


def test_record_saves_only_while_recording(tmp_path, monkeypatch):
    monkeypatch.setattr(record, "CsiSource", FakeCsi)
    writer = RecordingWriter(str(tmp_path / "rec"), 1, 100)
    recording = threading.Event()
    stream, _ = record.build(config, writer, recording)
    writer.start(record.make_meta(config))
    stream.start()
    time.sleep(0.1)
    assert writer.saved == 0 and writer._queue.qsize() == 0
    recording.set()
    time.sleep(0.15)
    recording.clear()
    stream.stop()
    writer.close()
    rows = read_index(str(tmp_path / "rec"))
    assert len(rows) >= 5 and rows[0]["exposure_us"] == "9000"
    assert read_meta(str(tmp_path / "rec"))["frame_size"] == list(config.FRONT_SIZE)


# ---------------------------------------------------------------- tune_colors

class FakeFrames:
    """Recorded-style frames from a list, for TuneApp."""
    live = False

    def __init__(self, frames):
        self.frames, self.index = frames, 0

    def latest(self):
        return self.frames[self.index] if self.frames else None

    def step(self, delta):
        self.index = min(max(self.index + delta, 0), len(self.frames) - 1)

    def label(self):
        return f"{self.index + 1} / {len(self.frames)}"


def scene_frame():
    img = cv2.resize(scene(), (640, 480), interpolation=cv2.INTER_NEAREST)
    return Frame(img, 0.0, 1, "front")


@pytest.fixture
def tune_app(tmp_path, monkeypatch):
    monkeypatch.setattr(config, "FRONT_BANDS", BANDS)
    target = tmp_path / "config.py"
    target.write_text(open(config_writer.config_path()).read())
    monkeypatch.setattr(config_writer, "config_path", lambda: str(target))
    app = tune_colors.TuneApp(config, FakeFrames([scene_frame()]))
    assert app.draw().shape == (480, 800, 3)
    return app


def screen_xy(app, x, y):
    # Lane-size pixel -> where it is drawn on a step screen.
    scale = app.shown[2]
    return int((x + 0.5) * scale), int((y + 0.5) * scale)


def test_config_with_overrides_only_given_values():
    cfg = tune_colors.config_with({"YELLOW_H_MIN": 5})
    assert cfg.YELLOW_H_MIN == 5 and cfg.YELLOW_H_MAX == config.YELLOW_H_MAX
    assert config.YELLOW_H_MIN != 5                 # the config module itself is untouched
    assert cfg.CONTROL_HZ == config.CONTROL_HZ


def test_fit_covers_every_tap_with_margins():
    fit = tune_colors.fit_values("yellow", [(25, 200, 180), (28, 150, 120)])
    assert fit == {"YELLOW_H_MIN": 25 - tune_colors.H_MARGIN,
                   "YELLOW_H_MAX": 28 + tune_colors.H_MARGIN,
                   "YELLOW_S_MIN": 150 - tune_colors.SV_MARGIN,
                   "YELLOW_V_MIN": int(120 * tune_colors.YELLOW_V_FRAC)}
    red = tune_colors.fit_values("red", [(2, 160, 150), (176, 140, 150)])
    assert red["RED_H_LOW_MAX"] == 2 + tune_colors.H_MARGIN
    assert red["RED_H_HIGH_MIN"] == 176 - tune_colors.H_MARGIN
    # Road taps set the colour test only: the dark cut limits come from --survey.
    assert tune_colors.fit_values("road", [(0, 20, 60)]) == {
        "ROAD_S_MAX": 20 + tune_colors.SV_MARGIN}
    assert tune_colors.fit_values("red", []) == {}


def test_overlapping_road_taps_are_reported_not_written():
    m = tune_colors.ROAD_V_MARGIN
    assert tune_colors.road_overlap([(0, 20, 100)], [(0, 20, 105)]) == (100, 105)
    assert tune_colors.road_overlap([(0, 20, 100)], [(0, 20, 100 + 2 * m - 1)]) is not None
    assert tune_colors.road_overlap([(0, 20, 100)], [(0, 20, 100 + 2 * m)]) is None
    assert tune_colors.road_overlap([(0, 20, 100)], []) is None
    assert "ROAD_V_T_MIN" not in tune_colors.PARAMS and "ROAD_V_T_MAX" not in tune_colors.PARAMS


def test_tidy_clamps_and_keeps_min_below_max():
    values = {name: getattr(config, name) for name in tune_colors.PARAMS}
    values.update(YELLOW_H_MIN=40, YELLOW_H_MAX=30, RED_S_MIN=300)
    tune_colors.tidy(values)
    assert values["YELLOW_H_MAX"] == 40 and values["RED_S_MIN"] == 255
    values.update(YELLOW_H_MIN=40, YELLOW_H_MAX=30)
    tune_colors.tidy(values, moved="YELLOW_H_MAX")
    assert values["YELLOW_H_MIN"] == 30


def test_taps_set_values_and_every_tap_passes(tune_app):
    app = tune_app
    app.tap(screen_xy(app, int(CX), 120))                     # the yellow line
    assert app.values["YELLOW_H_MIN"] != config.YELLOW_H_MIN or \
        app.values["YELLOW_S_MIN"] != config.YELLOW_S_MIN
    app.draw()
    cfg = app.cfg_now()
    assert app._tap_results(app.step, cfg, app.taps["yellow"], None) == [True]
    app.press("next")
    assert app.step.key == "road"
    app.draw()
    app.tap(screen_xy(app, 100, 120))                         # road
    app.press("mode:not")
    app.tap(screen_xy(app, 10, 120))                          # grass beside it
    assert [t.miss for t in app.taps["road"]] == [False, True]
    app.draw()
    masks = app.shown[1]
    assert masks.road[120, 100] == 255 and masks.road[120, 10] == 0
    app.press("next")
    assert app.step.key == "red"
    app.press("next")                                         # no sign: keep red
    assert app.page == "review"
    app.draw()
    assert "apply" in {z.name for z in app.zones}


def test_undo_reset_and_adjust(tune_app):
    app = tune_app
    app.tap(screen_xy(app, int(CX), 120))
    app.press("undo")
    assert app.taps["yellow"] == [] and app.changed() == {}
    app.press("chip:0")
    app.press("adj:10")
    app.press("adj:10")
    assert app.values["YELLOW_H_MIN"] == config.YELLOW_H_MIN + 20
    assert app.values["YELLOW_H_MAX"] >= app.values["YELLOW_H_MIN"]
    app.press("view:mask")
    app.draw()
    app.press("reset")
    assert app.changed() == {}


def test_apply_writes_only_the_changed_values(tune_app):
    app = tune_app
    app.press("chip:2")
    app.press("adj:-10")
    for _ in tune_colors.STEPS:
        app.press("next")
    assert app.page == "review"
    app.press("apply")
    assert app.page == "applied"
    app.draw()
    text = open(config_writer.config_path()).read()
    assert f"YELLOW_S_MIN = {config.YELLOW_S_MIN - 10}" in text
    assert f"YELLOW_H_MIN = {config.YELLOW_H_MIN}" in text
    assert os.path.exists(app.backup)
    app.press("done")
    assert app.done


def test_quit_without_apply_prints_values(tune_app, capsys):
    tune_app.press("adj:1")
    tune_app.press("quit")
    assert tune_app.done
    assert f"YELLOW_H_MIN = {config.YELLOW_H_MIN + 1}" in capsys.readouterr().out


def test_recorded_frames_step_and_waiting_camera(tmp_path, monkeypatch):
    monkeypatch.setattr(config, "FRONT_BANDS", None)
    make_recording(tmp_path / "rec", [0, 10, 20])
    frames = tune_colors.RecordingFrames(str(tmp_path / "rec"))
    app = tune_colors.TuneApp(config, frames)
    app.draw()
    app.key("right")
    app.press("frame:1")
    assert frames.index == 2 and frames.label() == "3 / 3"
    app.key("enter")
    app.key("enter")
    app.key("enter")
    assert app.page == "review"
    app.draw()                                    # no FRONT_BANDS: says so, no crash
    empty = tune_colors.TuneApp(config, FakeFrames([]))
    assert empty.draw().shape == (480, 800, 3)


# ---------------------------------------------------------------- replay

def test_replay_prints_one_line_per_frame(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(config, "FRONT_BANDS", BANDS)
    monkeypatch.setattr(config, "STEER_SMOOTH", 0.0)
    rec = tmp_path / "rec"
    make_recording(rec, [0, 20, -20])
    replay.run(str(rec), speed=0, window=False, cfg=config)
    lines = [line for line in capsys.readouterr().out.splitlines() if line.startswith("seq")]
    assert len(lines) == 3
    steers = [float(line.split("steer ")[1].split()[0]) for line in lines]
    assert steers[0] == pytest.approx(0.0, abs=0.02)
    assert steers[1] < 0 < steers[2]                    # line right -> steer right, and back


def test_replay_needs_bands(tmp_path, monkeypatch):
    monkeypatch.setattr(config, "FRONT_BANDS", None)
    with pytest.raises(SystemExit):
        replay.run(str(tmp_path), speed=0, window=False, cfg=config)


# ---------------------------------------------------------------- imu_drift_test

from robot_types import ImuSample, MotorCmd  # noqa: E402
from tools import imu_drift_test  # noqa: E402


def imu_sample(yaw=0.0, rate=0.0, t=0.0, drift=0.0):
    return ImuSample(yaw, rate, True, 3, drift, t)


def test_yaw_change_per_second():
    assert imu_drift_test.yaw_change_dps(imu_sample(yaw=12.0, t=1.1), imu_sample(yaw=10.0, t=1.0)) \
        == pytest.approx(20.0)
    assert imu_drift_test.yaw_change_dps(imu_sample(t=1.0), None) is None
    assert imu_drift_test.yaw_change_dps(imu_sample(t=1.0), imu_sample(t=1.0)) is None


@pytest.mark.parametrize("rate,change,flag", [
    (20.0, 19.0, False),          # agree (turning left)
    (-20.0, -19.0, False),        # agree (turning right)
    (20.0, -19.0, True),          # disagree
    (-20.0, 19.0, True),
    (1.0, -19.0, False),          # gyro rate too small to judge
    (20.0, -1.0, False),          # yaw change too small to judge
    (20.0, None, False),          # no previous sample
])
def test_sign_mismatch(rate, change, flag):
    assert imu_drift_test.sign_mismatch(rate, change, config) == flag


def test_status_line_flags_mismatch():
    line = imu_drift_test.status_line(imu_sample(yaw=5.0, rate=20.0), -19.0, True)
    assert "SIGN MISMATCH" in line and "+20.00" in line and "-19.00" in line
    assert "SIGN MISMATCH" not in imu_drift_test.status_line(imu_sample(), None, False)


class FakeDriftSaber:
    def __init__(self):
        self.sent = []

    def set(self, cmd):
        self.sent.append(cmd)


def test_report_feeds_motors_and_counts_mismatches(monkeypatch, capsys):
    monkeypatch.setattr(config, "DRIFT_TEST_PRINT_HZ", 1000)
    saber, run = FakeDriftSaber(), imu_drift_test.Run()
    samples = iter([imu_sample(yaw=0.0, rate=20.0, t=0.0), imu_sample(yaw=-2.0, rate=20.0, t=0.1)])

    class Slot:
        def get(self):
            return next(samples, None) or run.last

    imu_drift_test.report(Slot(), saber, run, 0.02, config)
    assert saber.sent and saber.sent[0] == MotorCmd(config.DRIFT_TEST_SPEED, config.DRIFT_TEST_SPEED)
    assert run.first.t == 0.0 and run.mismatches == 1
    assert "SIGN MISMATCH" in capsys.readouterr().out


def test_summary():
    run = imu_drift_test.Run(first=imu_sample(yaw=0.0, t=0.0),
                             last=imu_sample(yaw=1.0, t=10.0, drift=0.05))
    text = imu_drift_test.summary(run)
    assert "+0.050" in text and "+1.00 deg" in text and "+0.100 deg/s" in text
    assert imu_drift_test.summary(imu_drift_test.Run()) == "No IMU samples received"


# ---------------------------------------------------------------- weave_report

import datetime  # noqa: E402

from loop_log import LoopLog  # noqa: E402
from robot_types import DriveCmd, LaneEstimate, State  # noqa: E402
from tools import weave_report  # noqa: E402


def write_weave_log(directory):
    # Known numbers. IDLE rows (huge error) must be ignored. Segment 1:
    # lateral +/-10 mm, heading +/-0.02 rad, steer flips 3 times in 0.3 s.
    # A SAFE_STOP row splits it from segment 2 (0.1 s, no lateral, no flips).
    rows = [(0.0, State.IDLE, 0.5, 0.5, 0.0)]
    for i, sign in enumerate((1, -1, 1, -1)):
        rows.append((1.0 + i * 0.1, State.LANE_FOLLOW, sign * 0.01, sign * 0.02, sign * 0.1))
    rows.append((1.4, State.SAFE_STOP, -0.01, 0.02, 0.0))
    rows += [(2.0, State.LANE_FOLLOW, None, 0.02, 0.1), (2.1, State.LANE_FOLLOW, None, 0.02, 0.1)]
    log = LoopLog(str(directory), config, start=datetime.datetime(2026, 10, 11, 16, 0, 0))
    for t, state, lateral, heading, steer in rows:
        log.write(t, state, LaneEstimate(lateral, heading, 0.9, t), None,
                  DriveCmd(speed=0.7, steer=steer))
    log.close()
    return log.path


def test_weave_report_known_numbers(tmp_path):
    gains, rows = weave_report.read_log(write_weave_log(tmp_path))
    assert gains["KD_YAW"] == str(config.KD_YAW)
    s = weave_report.summarize(rows)
    assert s["rows"] == 6
    assert s["seconds"] == pytest.approx(0.4)
    assert s["lat_rms_mm"] == pytest.approx(10.0)
    assert s["lat_peak_mm"] == pytest.approx(10.0)
    assert s["head_rms_deg"] == pytest.approx(math.degrees(0.02))
    assert s["flips_per_s"] == pytest.approx(3 / 0.4)


def test_weave_report_off_road_spread():
    # Decision 049: |yaw_off_road_deg| over LANE_FOLLOW rows; a log from
    # before the column shows --.
    rows = [{"t": str(i * 0.1), "state": "LANE_FOLLOW", "lateral_err_m": "", "heading_err_rad": "",
             "steer": "0", "yaw_off_road_deg": str(v)} for i, v in enumerate(range(-50, 51))]
    rows.append({"t": "11", "state": "TURN", "lateral_err_m": "", "heading_err_rad": "",
                 "steer": "0", "yaw_off_road_deg": "90"})              # not a straight
    s = weave_report.summarize(rows)
    assert (s["off_p50_deg"], s["off_p99_deg"], s["off_max_deg"]) == (25.0, 50.0, 50.0)
    assert s["off_past_recover"] == pytest.approx(sum(abs(v) > config.RECOVER_DEG
                                                      for v in range(-50, 51)) / 101)
    old = weave_report.summarize([{k: v for k, v in r.items() if k != "yaw_off_road_deg"} for r in rows])
    assert old["off_max_deg"] is None
    assert "off road |deg| p50 -- p99 -- max --" in weave_report.format_line("x.csv", {}, old)


def test_weave_report_no_lane_follow_rows():
    s = weave_report.summarize([{"t": "0", "state": "IDLE", "lateral_err_m": "0.1",
                                 "heading_err_rad": "0", "steer": "0"}])
    assert s["rows"] == 0 and s["lat_rms_mm"] is None and s["flips_per_s"] is None
    assert "lat rms -- peak -- mm" in weave_report.format_line("x.csv", {}, s)


def test_weave_report_one_line_per_log(tmp_path, monkeypatch, capsys):
    a = write_weave_log(tmp_path / "a")
    b = write_weave_log(tmp_path / "b")
    monkeypatch.setattr(sys, "argv", ["weave_report", a, b])
    weave_report.main()
    lines = capsys.readouterr().out.splitlines()
    assert len(lines) == 2
    assert lines[0].startswith("run_20261011_160000.csv  KD_YAW=")
    assert "lat rms 10.0 peak 10.0 mm" in lines[0] and "steer flips 7.50/s" in lines[0]


# ---------------------------------------------------------------- road cut survey

def test_survey_reports_raw_otsu_clipping_and_lane(tmp_path, capsys):
    make_recording(tmp_path / "rec", [0, 10, 20])
    cfg = tune_colors.config_with({"ROAD_V_T_MIN": 0, "ROAD_V_T_MAX": 1})
    (row,) = tune_colors.survey_road_cut([str(tmp_path / "rec")], cfg)
    assert row["name"] == "rec" and len(row["otsu"]) == 3
    assert row["above"] == 1.0 and row["below"] == 0.0         # a limit of 1 clips every frame
    tune_colors.main(["--survey", str(tmp_path / "rec")])
    out = capsys.readouterr().out
    assert "rec" in out and "raw Otsu" in out


# ---------------------------------------------------------------- colour check

def tinted_frame(road_bgr):
    # scene_frame with its road painted road_bgr.
    img = scene_frame().image.copy()
    img[(img == ROAD).all(axis=2)] = road_bgr
    return Frame(img, 0.0, 1, "front")


def test_colour_check_passes_a_grey_road_and_fails_a_blue_one(monkeypatch, capsys):
    monkeypatch.setattr(config, "FRONT_BANDS", BANDS)
    grey = tune_colors.road_colour_check([scene_frame()] * 3, config)
    assert grey["rejected"] == 0.0 and grey["frames"] == 3 and grey["conf"] > 0.5
    # Dark and blue (H about 105, S about 170): what a bluer lock does to the road.
    blue = tune_colors.road_colour_check([tinted_frame((90, 50, 30))] * 3, config)
    assert blue["rejected"] == 1.0 and blue["road_s"] > config.ROAD_S_MAX
    assert tune_colors.print_colour_check("grey", grey, config)
    assert not tune_colors.print_colour_check("blue", blue, config, {"gain": 2.89})
    out = capsys.readouterr().out
    assert "grey: colour OK" in out and "blue: colour FAILED" in out
    assert "blue: exposure lock gain=2.89" in out


def test_live_colour_check_takes_distinct_frames(monkeypatch):
    # The camera thread may hand out the same frame twice: it counts once.
    monkeypatch.setattr(config, "COLOUR_CHECK_FRAMES", 3)
    seqs = iter([1, 1, 2, 2, 2, 3, 4])

    class Live:
        def latest(self):
            return Frame(None, 0.0, next(seqs), "front")

    assert [f.seq for f in tune_colors.live_check_frames(Live(), config)] == [1, 2, 3]


def test_colour_check_on_recordings_reads_the_first_frames(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(config, "FRONT_BANDS", BANDS)
    monkeypatch.setattr(config, "COLOUR_CHECK_FRAMES", 2)
    make_recording(tmp_path / "rec", [0, 10, 20])
    tune_colors.main(["--check", str(tmp_path / "rec")])
    out = capsys.readouterr().out
    assert "rec: 2 frames" in out and "rec: colour OK" in out


def test_compare_cuts_reports_lane_and_cues_per_cut(tmp_path, capsys):
    from tools import compare_cuts
    make_recording(tmp_path / "rec", [0, 10, 20])
    assert set(compare_cuts.cuts(config).values()) == {
        (146, 146), (0, 255), (config.ROAD_V_T_MIN, config.ROAD_V_T_MAX)}
    s = compare_cuts.recording_stats(str(tmp_path / "rec"), config)
    # scene() draws the road a constant width in pixels, so on the ground it
    # widens with distance: a flare on every frame, whatever the cut.
    assert s["frames"] == 3 and s["found"] == 1.0 and s["cross"] == 0 and s["flare"] == 3
    assert compare_cuts.seam_false_cues(config) == []
    compare_cuts.main([str(tmp_path / "rec")])
    out = capsys.readouterr().out
    assert "rec" in out and "seam" in out


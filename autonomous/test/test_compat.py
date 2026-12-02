"""Old loop logs and recordings still load (cleanup PR, decision 013).

Real files, cut down: a loop log written by main.py on 2026-11-30
(test/data/compat/loop_log_*.csv: the gains line, the header and 200 rows
around its LANE_FOLLOW stretch) and three front and two side frames of
recordings/run_20261116_154123 with their meta.json and frames.csv. When a
type, field or column is removed, these files must still go through the
tools that read them: replay, the replay screen and steer_report's latency.
"""
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from control.lane_controller import LaneController  # noqa: E402
from perception.front_lane import LaneTracker  # noqa: E402
from perception.side_surface import process_side_frame  # noqa: E402
from tools import replay_screen, steer_report  # noqa: E402
from tools.recording import iter_frames, read_meta  # noqa: E402
from tools.replay import replay_step  # noqa: E402

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "compat")
LOG = os.path.join(DATA, "loop_log_run_20261130_162148_excerpt.csv")
REC = os.path.join(DATA, "run_20261116_154123_excerpt")


def test_old_loop_log_loads_in_the_replay_screen():
    rows = replay_screen.read_loop_log(LOG)
    assert len(rows) == 200
    assert all(isinstance(row["t"], float) for row in rows)
    assert {row["state"] for row in rows} == {"IDLE", "LANE_FOLLOW"}


def test_old_loop_log_loads_in_steer_report():
    t, heading, rate = steer_report.latency_columns(LOG)
    assert len(t) == len(heading) == len(rate) > 0
    # The robot wasn't twisted by hand in this log, so the latency tool must
    # refuse it with its own message, not fail on a missing column.
    with pytest.raises(ValueError, match="turning"):
        steer_report.latency_from_log(LOG, config)


def test_old_recording_replays():
    assert read_meta(REC)["camera"] == "front"
    lane_ctrl, tracker = LaneController(config), LaneTracker()
    frames = list(iter_frames(REC))
    assert len(frames) == 3
    for frame in frames:
        result, lane, drive, motor = replay_step(frame, lane_ctrl, config, tracker)
        assert result.seq == frame.seq and -1.0 <= motor.left <= 1.0 and -1.0 <= motor.right <= 1.0
    sides = list(iter_frames(os.path.join(REC, "side")))
    assert len(sides) == 2
    for frame in sides:
        assert 0.0 <= process_side_frame(frame, config).road_frac <= 1.0


def test_old_recording_and_log_load_in_the_playback():
    pb = replay_screen.Playback(REC, config, log_path=LOG, clock=lambda: 0.0)
    assert len(pb.rows) == 3 and len(pb.side_rows) == 2
    assert pb.draw().shape == (config.DISPLAY_SIZE[1], config.DISPLAY_SIZE[0], 3)
    assert np.isfinite(pb.t)

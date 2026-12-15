"""Tests for loop_log.py (per-loop CSV log). No hardware.

Run with:  python -m pytest test/test_loop_log.py
"""
import csv
import datetime
import os
import sys

import pytest

# Let `python test/<file>.py` find modules in autonomous/.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from loop_log import COLUMNS, LoopLog
from robot_types import (DriveCmd, ImuSample, LaneEstimate, LocationObs, RunMode,  # noqa: E402
                         SignType, SignVote, State, Surface, Zone)

START = datetime.datetime(2026, 10, 11, 15, 30, 5)


def lane(lateral=0.012, heading=-0.03, conf=0.9):
    return LaneEstimate(lateral, heading, conf, 0.0)


def imu(yaw=4.5, rate=-12.25, valid=True):
    return ImuSample(yaw, rate, valid, 3, 0.0, 0.0)


def read(path):
    with open(path, newline="") as f:
        lines = f.read().splitlines()
    return lines[0], list(csv.reader(lines[1:]))


def test_file_named_by_start_time_with_gains_then_header(tmp_path):
    log = LoopLog(str(tmp_path / "logs"), config, start=START)
    log.close()
    assert log.path == str(tmp_path / "logs" / "run_20261011_153005.csv")
    first, rows = read(log.path)
    assert first == (f"# KD_YAW={config.KD_YAW} KP_LAT={config.KP_LAT} "
                     f"KH={config.KH} CRUISE_SPEED={config.CRUISE_SPEED}")
    assert tuple(rows[0]) == COLUMNS


def test_first_line_carries_the_exposure_lock(tmp_path):
    # The lock's values follow the gains as more NAME=value items, so every
    # reader of the first line (weave_report.read_log) still parses it.
    from tools.weave_report import read_log
    lock = {"exposure_us": 9982, "gain": 2.89265537, "colour_gains": [1.9, 1.6], "lux": None}
    log = LoopLog(str(tmp_path), config, start=START, lock=lock)
    log.write(1.0, State.IDLE, lane(), imu(), DriveCmd(speed=0.0, steer=0.0))
    log.close()
    first, rows = read(log.path)
    assert first.endswith(f" CRUISE_SPEED={config.CRUISE_SPEED} lock_exposure_us=9982 "
                          "lock_gain=2.893 lock_colour_gains=1.9/1.6 lock_lux=None")
    gains, log_rows = read_log(log.path)
    assert gains["lock_gain"] == "2.893" and gains["KH"] == str(config.KH)
    assert len(log_rows) == 1 and log_rows[0]["state"] == "IDLE"


def test_rows_hold_the_loop_values(tmp_path):
    log = LoopLog(str(tmp_path), config, start=START)
    log.write(12.3456789, State.LANE_FOLLOW, lane(), imu(), DriveCmd(speed=0.7, steer=-0.125))
    log.close()
    _, rows = read(log.path)
    assert rows[1] == ["12.3457", "LANE_FOLLOW", "0.012", "-0.03", "0.9",
                       "4.5", "-12.25", "1", "-0.125", "0.7", "", "", "", "", "", "", "", "", "", "", "", "",
                       "0"]


def test_missing_values_are_empty_cells(tmp_path):
    log = LoopLog(str(tmp_path), config, start=START)
    log.write(1.0, State.LANE_FOLLOW, lane(lateral=None, heading=None, conf=0.0), None,
              DriveCmd(speed=0.3, steer=0.0))
    log.write(1.1, State.LANE_FOLLOW, lane(), imu(valid=False), DriveCmd(speed=0.3, steer=0.0))
    log.close()
    _, rows = read(log.path)
    assert rows[1] == ["1.0000", "LANE_FOLLOW", "", "", "0", "", "", "0", "0", "0.3",
                       "", "", "", "", "", "", "", "", "", "", "", "", "0"]
    assert rows[2][7] == "0"                       # invalid sample: imu_valid 0


def test_quiz_columns(tmp_path):
    # Mode, zone, s (negative before the centre), source and the voted sign;
    # zone, s and source empty with no junction pass under way.
    loc = LocationObs(Zone.PAUSE, True, False, 0.25, 1.0, "dashes", 0.0)
    no_pass = LocationObs(Zone.CONTINUE, False, False, None, 0.0, "none", 0.0)
    log = LoopLog(str(tmp_path), config, start=START)
    log.write(1.0, State.APPROACH, lane(), imu(), DriveCmd(0.3, 0.0), RunMode.QUIZ_INTERSECTION,
              loc, SignVote(SignType.LEFT, None, 0.5))
    log.write(1.1, State.IDLE, lane(), imu(), DriveCmd(0.0, 0.0), RunMode.DRIVE, no_pass, None,
              Surface.ROAD)
    log.close()
    _, rows = read(log.path)
    named = dict(zip(COLUMNS, rows[1]))
    assert (named["mode"], named["zone"], named["s"], named["loc_source"], named["sign"]) == \
        ("QUIZ_INTERSECTION", "PAUSE", "-0.25", "dashes", "LEFT")
    later = dict(zip(COLUMNS, rows[2]))
    assert [later[c] for c in COLUMNS[COLUMNS.index("mode"):]] == \
        ["DRIVE", "", "", "", "", "ROAD", "", "", "", "", "", "", "0"]
    assert named["side_surface"] == "" and named["side_edge"] == "" and named["side_err_m"] == ""


def test_axle_line_column(tmp_path):
    # The side camera's cross road line ahead of the rear axle (assist (b)).
    log = LoopLog(str(tmp_path), config, start=START)
    log.write(1.0, State.TURN, lane(), imu(), DriveCmd(0.3, 0.0), axle_line_x_m=0.0123)
    log.close()
    _, rows = read(log.path)
    assert dict(zip(COLUMNS, rows[1]))["axle_line_x_m"] == "0.0123"


def test_side_check_columns(tmp_path):
    # The side camera's latest edge this pass and the estimate's error there.
    loc = LocationObs(Zone.TURN, True, True, 0.1, 1.0, "side", 0.0,
                      side_edge="ENTRY", side_error_m=0.042)
    log = LoopLog(str(tmp_path), config, start=START)
    log.write(1.0, State.CROSS, lane(), imu(), DriveCmd(0.3, 0.0), RunMode.QUIZ_INTERSECTION, loc)
    log.close()
    _, rows = read(log.path)
    named = dict(zip(COLUMNS, rows[1]))
    assert (named["side_edge"], named["side_err_m"]) == ("ENTRY", "0.042")


def test_stop_reason_column(tmp_path):
    # Every SAFE_STOP's reason is in the log (the course trials read it there).
    log = LoopLog(str(tmp_path), config, start=START)
    log.write(1.0, State.SAFE_STOP, lane(), imu(), DriveCmd(0.0, 0.0), RunMode.DRIVE,
              stop_reason="turn timeout")
    log.write(1.1, State.IDLE, lane(), imu(), DriveCmd(0.0, 0.0), RunMode.DRIVE)
    log.close()
    _, rows = read(log.path)
    assert dict(zip(COLUMNS, rows[1]))["stop_reason"] == "turn timeout"
    assert dict(zip(COLUMNS, rows[2]))["stop_reason"] == ""


def test_reacquire_s_column(tmp_path):
    # How long REACQUIRE has been driving (decision 006: to measure its timeout).
    log = LoopLog(str(tmp_path), config, start=START)
    log.write(1.0, State.REACQUIRE, lane(), imu(), DriveCmd(0.3, 0.0), RunMode.DRIVE,
              reacquire_s=0.1667)
    log.write(1.1, State.LANE_FOLLOW, lane(), imu(), DriveCmd(0.3, 0.0), RunMode.DRIVE)
    log.close()
    _, rows = read(log.path)
    assert dict(zip(COLUMNS, rows[1]))["reacquire_s"] == "0.1667"
    assert dict(zip(COLUMNS, rows[2]))["reacquire_s"] == ""


def test_yaw_off_road_column(tmp_path):
    # Decision 049: the IMU's yaw minus road_yaw (+ = pointing left of the
    # road), empty when either isn't there.
    log = LoopLog(str(tmp_path), config, start=START)
    log.write(1.0, State.LANE_FOLLOW, lane(), imu(), DriveCmd(0.3, 0.0), RunMode.DRIVE,
              yaw_off_road_deg=-12.5)
    log.write(1.1, State.LANE_FOLLOW, lane(), imu(), DriveCmd(0.3, 0.0), RunMode.DRIVE)
    log.close()
    _, rows = read(log.path)
    assert dict(zip(COLUMNS, rows[1]))["yaw_off_road_deg"] == "-12.5"
    assert dict(zip(COLUMNS, rows[2]))["yaw_off_road_deg"] == ""


def test_override_column(tmp_path):
    # Decision 059: 1 while the operator's override is on.
    log = LoopLog(str(tmp_path), config, start=START)
    log.write(1.0, State.SEARCH, lane(), imu(), DriveCmd(0.3, 0.0), RunMode.DRIVE, override=True)
    log.write(1.1, State.SEARCH, lane(), imu(), DriveCmd(0.3, 0.0), RunMode.DRIVE)
    log.close()
    _, rows = read(log.path)
    assert COLUMNS[-1] == "override"
    assert [dict(zip(COLUMNS, r))["override"] for r in rows[1:]] == ["1", "0"]


def test_rows_are_buffered_until_close(tmp_path):
    # No flush per row: nothing reaches the file until close().
    log = LoopLog(str(tmp_path), config, start=START)
    for i in range(30):
        log.write(i / 30, State.LANE_FOLLOW, lane(), imu(), DriveCmd(speed=0.7, steer=0.1))
    assert os.path.getsize(log.path) == 0
    log.close()
    _, rows = read(log.path)
    assert len(rows) == 31
    log.close()                                    # second close is harmless


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))

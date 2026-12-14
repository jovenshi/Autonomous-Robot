"""The end of the course (decision 041; docs/DESIGN.md, End of the course).

The front camera sees the black end mat (color.end_mat_view) -> FINISHED:
hold road_yaw onto the mat until the side camera reads the mat beside the
robot, then stop.

Run from the autonomous/ folder:  python -m pytest test/test_end_of_course.py
"""
import glob
import os
import sys

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from behavior.state_machine import Behaviour  # noqa: E402
from control.command import drive_for_state  # noqa: E402
from control.lane_controller import LaneController  # noqa: E402
from control.turn_controller import hold_steer  # noqa: E402
from perception.color import end_mat_view, make_front_masks, mask_grass, mask_road  # noqa: E402
from robot_types import (Frame, FrontLaneObs, FrontResult, ImuSample, LaneEstimate,  # noqa: E402
                         RoadYaw, SideResult, State, UiCommand)

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "end_mat")
DT = 1.0 / 30
ROAD = RoadYaw(10.0, 0.0, True)
LANE_OBS = FrontLaneObs(0.0, 0.0, 0.9, (), None, 0.0, 0)
VIEW = np.zeros((2, 2, 3), np.uint8)


# ---------------------------------------------------------------- perception

def frames(prefix):
    return sorted(glob.glob(os.path.join(DATA, prefix + "_*.png")))


def view_of(path):
    image = cv2.imread(path)
    return end_mat_view(make_front_masks(Frame(image, 0.0, 0, "front"), config), config)


@pytest.mark.parametrize("path", frames("endmat"), ids=os.path.basename)
def test_end_mat_is_seen_on_the_black_mat(path):
    # Demo room, 2026-12-10: 161659 (good lock, the robot driving onto it),
    # 165519 (a darker lock), 162345 (the 2699 K lock, the carpet's edge in
    # the top band).
    assert view_of(path)


@pytest.mark.parametrize("path", [p for kind in ("road", "seam", "carpet", "floor", "glare")
                                  for p in frames(kind)], ids=os.path.basename)
def test_end_mat_is_not_seen_on_road_carpet_floor_or_glare(path):
    # The road and the mat's seam have grass or yellow; the carpet (a left
    # turn at the mat's edge), the test room's floor and sun glare have
    # neither, but are bright.
    assert not view_of(path)


def test_front_masks_share_one_grass_mask():
    image = cv2.imread(frames("road")[0])
    masks = make_front_masks(Frame(image, 0.0, 0, "front"), config)
    assert np.array_equal(masks.grass, mask_grass(masks.hsv, config))
    roi = (0, 0, masks.hsv.shape[1], masks.hsv.shape[0])
    assert np.array_equal(mask_road(masks.hsv, roi, config),
                          mask_road(masks.hsv, roi, config, grass=masks.grass))


# ---------------------------------------------------------------- behaviour

def front(seq, t, end_mat=True):
    return FrontResult(VIEW, LANE_OBS, None, None, 80.0, t, seq, end_mat=end_mat)


def side(seq, t, frac):
    return SideResult(VIEW, 100.0, t, seq, road_frac=frac)


def imu(t, valid=True):
    return ImuSample(ROAD.yaw_deg, 0.0, valid, 3, 0.0, t)


def lane(t):
    return LaneEstimate(0.0, 0.0, 0.9, t)


class Run:
    # A Behaviour driven loop by loop, with no junction (location None): a
    # new front frame every loop, the IMU on road_yaw.
    def __init__(self, state=State.LANE_FOLLOW, road_yaw=ROAD):
        self.b = Behaviour(config)
        self.t, self.seq, self.road_yaw = 1.0, 0, road_yaw
        if state == State.TURN:                        # mid-pivot, far from its target
            self.b._start_turn(1, road_yaw, self.t)
            self.b._set_phase("pivot", self.b.yaw_target_deg, self.t)
        else:
            self.b._enter(state, self.t)

    def loop(self, end_mat=True, side_r=None, imu_valid=True, commands=(), new_frame=True):
        self.t += DT
        self.seq += 1 if new_frame else 0
        return self.b.step(front(self.seq, self.t, end_mat), side_r, lane(self.t), self.road_yaw,
                           None, imu(self.t, imu_valid), list(commands), False, self.t)

    def drive(self):
        return drive_for_state(self.b.state, lane(self.t), imu(self.t), self.b,
                               LaneController(config), None, config, self.road_yaw)

    def to_finished(self):
        for _ in range(config.END_FRONT_FRAMES):
            self.loop()
        assert self.b.state == State.FINISHED


def test_front_cue_starts_finished_driving_onto_the_mat_on_road_yaw():
    run = Run()
    for _ in range(config.END_FRONT_FRAMES - 1):
        assert run.loop() == State.LANE_FOLLOW
    assert run.loop() == State.FINISHED and run.b.finish_phase == "onto_mat"
    drive = run.drive()
    assert drive.speed == config.APPROACH_SPEED
    assert drive.steer == hold_steer(ROAD.yaw_deg, ROAD.yaw_deg, config)


def test_front_cue_needs_new_frames_in_a_row():
    run = Run()
    for _ in range(config.END_FRONT_FRAMES - 1):
        run.loop()
    run.loop(end_mat=False)                            # one road frame restarts it
    for _ in range(config.END_FRONT_FRAMES - 1):
        assert run.loop() == State.LANE_FOLLOW
    for _ in range(3):
        assert run.loop(new_frame=False) == State.LANE_FOLLOW   # the same frame counts once
    assert run.loop() == State.FINISHED


def test_front_count_carries_from_cross_into_reacquire():
    # Both real arrivals saw the mat first in CROSS, then went on in REACQUIRE.
    run = Run(State.CROSS)
    assert run.loop() == State.REACQUIRE               # no pass: CROSS hands over at once
    for _ in range(config.END_FRONT_FRAMES - 2):
        assert run.loop() == State.REACQUIRE
    assert run.loop() == State.FINISHED


@pytest.mark.parametrize("state", [State.TURN, State.STOP_HOLD, State.IDLE])
def test_not_looked_for_outside_the_check_states(state):
    # A left turn at the mat's edge faces the carpet (decision 041).
    run = Run(state)
    for _ in range(3 * config.END_FRONT_FRAMES):
        assert run.loop() == state


def test_side_camera_on_the_mat_stops_the_robot():
    run = Run()
    run.to_finished()
    run.loop(side_r=side(1, run.t + DT, 0.1))          # the last mat's grass beside the robot
    for i in range(config.END_SIDE_FRAMES - 1):
        run.loop(side_r=side(2 + i, run.t + DT, 0.9))
        assert run.b.finish_phase == "onto_mat"
    run.loop(side_r=side(2 + config.END_SIDE_FRAMES, run.t + DT, config.SIDE_ROAD_MIN_FRAC))
    assert run.b.state == State.FINISHED and run.b.finish_phase == "stopped"
    assert run.drive().speed == 0.0 and run.drive().steer == 0.0
    assert run.loop(imu_valid=False) == State.FINISHED   # stopped: the IMU no longer matters


def test_stale_or_repeated_side_frames_do_not_count():
    run = Run()
    run.to_finished()
    old = side(1, run.t - 1.0, 1.0)                    # older than MAX_OBS_AGE_S
    for _ in range(2 * config.END_SIDE_FRAMES):
        run.loop(side_r=old)
    same = side(2, run.t + DT, 1.0)
    for _ in range(2 * config.END_SIDE_FRAMES):
        run.loop(side_r=same)
    assert run.b.finish_phase == "onto_mat"


def test_mat_not_reached_in_time_is_a_safe_stop():
    run = Run()
    run.to_finished()
    while run.t < 1.0 + config.END_ONTO_MAT_MAX_S + 0.5 and run.b.state == State.FINISHED:
        run.loop(side_r=side(run.seq, run.t + DT, 0.0))
    assert run.b.state == State.SAFE_STOP and run.b.stop_reason == "end mat not reached"


def test_imu_invalid_while_driving_onto_the_mat_is_a_safe_stop():
    run = Run()
    run.to_finished()
    assert run.loop(imu_valid=False) == State.SAFE_STOP
    assert run.b.stop_reason == "IMU invalid"


def test_no_road_direction_stops_at_once():
    run = Run(road_yaw=RoadYaw(0.0, 0.0, False))
    run.to_finished()
    assert run.b.finish_phase == "stopped" and run.drive().speed == 0.0


@pytest.mark.parametrize("command", [UiCommand.START, UiCommand.STOP])
def test_start_or_stop_from_finished_goes_to_idle(command):
    run = Run()
    run.to_finished()
    assert run.loop(commands=[command]) == State.IDLE and run.b.finish_phase is None

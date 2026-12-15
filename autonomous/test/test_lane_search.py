"""SEARCH (decision 049, Option A): a lane lost in LANE_FOLLOW or REACQUIRE,
with a fresh, valid IMU and road_yaw anchored this run, is searched for by
pivoting to face road_yaw; LANE_FOLLOW once it is back, SAFE_STOP "lane
lost" after LANE_SEARCH_TIMEOUT_S. Scripted Behaviour steps, then closed
loops through main's control_step on rendered straight-road frames with the
robot model (tools/lane_sim Plant). No robot needed."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
import main  # noqa: E402
from behavior.state_machine import Behaviour  # noqa: E402
from control.command import drive_for_state  # noqa: E402
from control.lane_controller import LaneController  # noqa: E402
from control.mixer import mix  # noqa: E402
from control.turn_controller import turn_steer  # noqa: E402
from perception.pipeline import process_front_frame  # noqa: E402
from robot_types import DriveCmd, Frame, ImuSample, LaneEstimate, RoadYaw, State, UiCommand  # noqa: E402
from test_intersection_quiz import loc, make_quiz_system, mid  # noqa: E402
from test_location import junction_scene  # noqa: E402
from tools.lane_sim import Plant  # noqa: E402

ROAD = RoadYaw(yaw_deg=0.0, t_anchor=0.0, valid=True)
UNANCHORED = RoadYaw(yaw_deg=0.0, t_anchor=0.0, valid=False)
DT = 1.0 / config.CONTROL_HZ


def seen(t, conf=0.9):
    return LaneEstimate(0.0, 0.0, conf, t)


def lost(t):
    return LaneEstimate(None, None, 0.0, t)


def heading(yaw, t, rate=0.0, valid=True):
    return ImuSample(yaw, rate, valid, 3, 0.0, t)


def step(beh, t, lane, yaw=0.0, road=ROAD, rate=0.0, imu_t=None, commands=(), location=None):
    imu = heading(yaw, t if imu_t is None else imu_t, rate)
    return beh.step(None, None, lane, road, None, imu, list(commands), False, t, location)


@pytest.fixture
def beh():
    b = Behaviour(config)
    step(b, 0.0, seen(0.0), commands=[UiCommand.START])
    assert step(b, 0.03, seen(0.03)) == State.LANE_FOLLOW
    return b


def lose_lane(beh, yaw=0.0, road=ROAD, t0=0.03):
    # Steps with no lane until just past LANE_LOST_TIMEOUT_S; returns the time.
    t = t0 + DT
    while t <= t0 + config.LANE_LOST_TIMEOUT_S + DT:
        step(beh, t, lost(t), yaw, road)
        t += DT
    return t - DT


# ---------------------------------------------------------------- scripted

@pytest.mark.parametrize("from_state", [State.LANE_FOLLOW, State.REACQUIRE])
def test_lane_lost_with_road_yaw_searches(beh, from_state, capsys):
    beh._enter(from_state, 0.03)
    t = lose_lane(beh, yaw=-12.0)
    assert beh.state == State.SEARCH and beh.search_pivot and beh.stop_reason is None
    assert "SEARCH: lane lost; pivoting +12.0 deg" in capsys.readouterr().out


@pytest.mark.parametrize("road, imu_t", [(UNANCHORED, None), (None, None), (ROAD, -1.0)])
def test_no_road_yaw_or_fresh_imu_stops_as_before(beh, road, imu_t):
    t = 0.03 + config.LANE_LOST_TIMEOUT_S + 0.05
    assert step(beh, t, lost(t), road=road, imu_t=imu_t) == State.SAFE_STOP
    assert beh.stop_reason == "lane lost"


def test_approach_is_unchanged(beh):
    # APPROACH holds road_yaw on a weak lane (decision 037) and, without an
    # IMU and road_yaw to hold, stops "lane lost": never SEARCH.
    reading = loc(mid(1))                                       # READ_SIGN: the pass's APPROACH
    beh._enter(State.APPROACH, 0.03)
    t = 0.03 + 3 * config.LANE_LOST_TIMEOUT_S
    assert step(beh, t, lost(t), location=reading) == State.APPROACH and beh.approach_hold
    beh._enter(State.APPROACH, t)
    t2 = t + config.LANE_LOST_TIMEOUT_S + 0.05
    assert step(beh, t2, lost(t2), road=UNANCHORED, location=reading) == State.SAFE_STOP
    assert beh.stop_reason == "lane lost"


def test_pivot_ends_when_turn_done(beh):
    t = lose_lane(beh, yaw=-12.0)
    for _ in range(config.TURN_SETTLE_FRAMES + 2):            # still swinging: not done
        t += DT
        step(beh, t, lost(t), yaw=-0.5, rate=config.TURN_SETTLE_MAX_DPS + 5.0)
    assert beh.search_pivot
    for _ in range(config.TURN_SETTLE_FRAMES):
        t += DT
        step(beh, t, lost(t), yaw=-0.5)
    assert beh.state == State.SEARCH and not beh.search_pivot


def test_lane_back_for_reacquire_frames_returns_to_lane_follow(beh, capsys):
    t = lose_lane(beh)
    for i in range(config.REACQUIRE_FRAMES - 1):
        t += DT
        assert step(beh, t, seen(t)) == State.SEARCH
    t += DT
    step(beh, t, lost(t))                                      # one miss restarts the count
    for i in range(config.REACQUIRE_FRAMES - 1):
        t += DT
        assert step(beh, t, seen(t)) == State.SEARCH
    t += DT
    assert step(beh, t, seen(t)) == State.LANE_FOLLOW
    assert "SEARCH: lane found after" in capsys.readouterr().out


def test_weak_lane_does_not_end_the_search(beh):
    t = lose_lane(beh)
    for i in range(3 * config.REACQUIRE_FRAMES):
        t += DT
        assert step(beh, t, seen(t, conf=config.REACQUIRE_CONF - 0.05)) == State.SEARCH


def test_lane_never_back_stops_after_the_limit(beh):
    t = lose_lane(beh)
    entered = t
    while t < entered + config.LANE_SEARCH_TIMEOUT_S - DT:
        t += DT
        assert step(beh, t, lost(t)) == State.SEARCH
    t = entered + config.LANE_SEARCH_TIMEOUT_S + 0.05
    assert step(beh, t, lost(t)) == State.SAFE_STOP
    assert beh.stop_reason == "lane lost"


def test_stale_imu_in_search_stops(beh):
    t = lose_lane(beh)
    assert step(beh, t + 0.5, lost(t + 0.5), imu_t=t) == State.SAFE_STOP
    assert beh.stop_reason == "IMU data stale"


def test_drive_pivots_to_road_yaw_then_stands_still(beh):
    # One motion selector (decision 012): Behaviour sets search_pivot,
    # drive_for_state carries it out.
    ctrl = LaneController(config)
    t = lose_lane(beh, yaw=-12.0)
    imu = heading(-12.0, t, rate=20.0)
    cmd = drive_for_state(State.SEARCH, lost(t), imu, beh, ctrl, None, config, ROAD)
    assert cmd == DriveCmd(config.TURN_SPEED, turn_steer(-12.0, 0.0, 20.0, config)) and cmd.steer > 0
    beh.search_pivot = False
    assert drive_for_state(State.SEARCH, lost(t), imu, beh, ctrl, None, config, ROAD) == DriveCmd(0.0, 0.0)
    beh.search_pivot = True
    assert drive_for_state(State.SEARCH, lost(t), imu, beh, ctrl, None, config, UNANCHORED) \
        == DriveCmd(0.0, 0.0)


# ---------------------------------------------------------------- closed loop

def run_straight(seconds, knock_deg=0.0, knock_t=None, dark=(), shove_m=0.0, mode=UiCommand.MODE_DRIVE,
                 ui_q=None):
    # The robot lane-following a straight road (no junction) from s = -3 m:
    # every loop the front camera sees the road from the robot's real pose,
    # and the robot model (tools/lane_sim Plant) moves it by the wheel
    # commands. knock_deg (+ = left) is added to its heading at knock_t, and
    # shove_m (+ = right) to its lateral offset; in
    # each (start, end) of dark no new front frame arrives (the lane drops
    # out). mode: the run mode's UiCommand; ui_q: a queue standing in for
    # the display's, to collect the UiPackets. Returns (states seen, the
    # system, the plant).
    sys_ = make_quiz_system()
    sys_.imu = object()                                       # an IMU is fitted
    sys_.ui_packet_q = ui_q
    sys_.commands.put(mode)
    sys_.commands.put(UiCommand.START)
    plant = Plant(config, DT)
    mps = plant.values["SPEED_MPS_PER_UNIT"]
    s_true, rate, yaw, states = -3.0, 0.0, 0.0, []
    for i in range(int(seconds * config.CONTROL_HZ)):
        t = 1.0 + i * DT
        if knock_t is not None and abs(t - knock_t) < DT / 2:
            plant.heading -= math.radians(knock_deg)
            plant.lateral += shove_m
        yaw = -math.degrees(plant.heading)
        if not any(a <= t < b for a, b in dark):
            view = junction_scene(round(s_true, 3), round(plant.lateral, 3), round(-yaw, 1), junction=False)
            sys_.front_slot.set(process_front_frame(Frame(view, t, i + 1, "front"), False, config))
        sys_.imu_slot.set(ImuSample(yaw, rate, True, 3, 0.0, t))
        main.control_step(sys_, t)
        drive = sys_.last_drive
        rate = plant.step(mix(drive, config), drive.speed)
        s_true += drive.speed * mps * math.cos(plant.heading) * DT
        if not states or states[-1] != sys_.behaviour.state:
            states.append(sys_.behaviour.state)
        if sys_.behaviour.state == State.SAFE_STOP:
            break
    return states, sys_, plant


@pytest.mark.parametrize("knock_deg", [25.0, -25.0])
def test_closed_loop_heading_knock_recovers(knock_deg):
    states, sys_, plant = run_straight(6.0, knock_deg, knock_t=2.0)
    assert sys_.road_yaw.get().valid
    assert State.SAFE_STOP not in states, sys_.behaviour.stop_reason
    assert states[-1] == State.LANE_FOLLOW
    assert abs(math.degrees(plant.heading)) < 5.0 and abs(plant.lateral) < 0.05


def test_closed_loop_knock_under_recover_deg_that_drops_the_lane_is_searched():
    # 18 deg (under RECOVER_DEG, so no pivot back) and 0.2 m sideways, away
    # from the line: the lane drops out, SEARCH faces the road again and
    # lane following takes back over.
    states, sys_, plant = run_straight(10.0, -18.0, knock_t=2.0, shove_m=0.2)
    assert states == [State.LANE_FOLLOW, State.SEARCH, State.LANE_FOLLOW]
    assert abs(math.degrees(plant.heading)) < 5.0 and abs(plant.lateral) < 0.05


def test_closed_loop_dropout_of_one_second_comes_back():
    states, sys_, plant = run_straight(5.0, dark=[(2.0, 3.0)])
    assert states == [State.LANE_FOLLOW, State.SEARCH, State.LANE_FOLLOW]
    assert abs(plant.lateral) < 0.05


def test_closed_loop_lane_never_back_stops_after_the_limit():
    states, sys_, plant = run_straight(2.0 + config.LANE_LOST_TIMEOUT_S + config.LANE_SEARCH_TIMEOUT_S + 1.0,
                                       dark=[(2.0, 99.0)])
    assert states == [State.LANE_FOLLOW, State.SEARCH, State.SAFE_STOP]
    assert sys_.behaviour.stop_reason == "lane lost"
    lost_s = sys_.behaviour.state_t - 2.0
    assert lost_s == pytest.approx(config.LANE_LOST_TIMEOUT_S + config.LANE_SEARCH_TIMEOUT_S, abs=0.3)

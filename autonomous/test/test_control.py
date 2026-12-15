"""Tests for control/ (lane_controller, turn_controller, speed_governor,
command, mixer).

Run from the autonomous/ folder:  python -m pytest test
"""
import copy
import math
import os
import sys
import types

import numpy as np
import pytest

# Let `python test/<file>.py` find modules in autonomous/.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from control.command import drive_for_state
from control.lane_controller import LaneController
from control.mixer import mix
from control.speed_governor import target_speed
from control.turn_controller import (front_assist_done, hold_steer, lane_lined_up, turn_done,  # noqa: E402
                                     turn_steer, vision_turn_steer)
from robot_types import (DriveCmd, FrontLaneObs, FrontResult, ImuSample, LaneEstimate, RoadYaw,
                         State)


def est(lateral=0.0, heading=0.0, conf=1.0):
    return LaneEstimate(lateral, heading, conf, 0.0)


@pytest.fixture
def no_smoothing(monkeypatch):
    monkeypatch.setattr(config, "STEER_SMOOTH", 0.0)


# ---------------------------------------------------------------- lane controller

def test_axle_right_of_line_steers_left(no_smoothing):
    steer = LaneController(config).update(est(lateral=0.05), 0.0, 1 / 30)
    assert steer == pytest.approx(config.KP_LAT * 0.05) and steer > 0


def test_pointing_left_steers_right(no_smoothing):
    assert LaneController(config).update(est(heading=-0.1), 0.0, 1 / 30) < 0


def test_yaw_rate_damps_steer(no_smoothing):
    ctrl = LaneController(config)
    calm = ctrl.update(est(lateral=0.05), 0.0, 1 / 30)
    assert ctrl.update(est(lateral=0.05), 20.0, 1 / 30) < calm


def run_lane_correction(kd, speed_mps=0.5, yaw_dps_per_steer=150.0, loops=90):
    # Closed loop on a simple kinematic robot: starts 5 cm right of the line,
    # square to the road. Steer sets the yaw rate (+ = left) seen next loop;
    # yaw rate turns the heading error, heading error moves the axle.
    # Each loop also asks an identical controller with yaw rate 0 what it
    # would have steered. Returns [(yaw_rate, lateral, steer, undamped)].
    cfg = types.SimpleNamespace(**{**vars(config), "KD_YAW": kd})
    ctrl, dt = LaneController(cfg), 1.0 / config.CONTROL_HZ
    lateral, heading, rate, log = 0.05, 0.0, 0.0, []
    for _ in range(loops):
        e = est(lateral=lateral, heading=heading)
        undamped = copy.deepcopy(ctrl).update(e, 0.0, dt)
        steer = ctrl.update(e, rate, dt)
        log.append((rate, lateral, steer, undamped))
        rate = yaw_dps_per_steer * steer
        heading -= math.radians(rate) * dt
        lateral += speed_mps * math.sin(heading) * dt
    return log


def test_kd_yaw_reduces_steer_while_turning_toward_line():
    # Right of the line (lateral +), steering left: once the robot is turning
    # left (rate +), the KD_YAW term asks for less left steer than P + H alone.
    log = run_lane_correction(config.KD_YAW)
    toward = [(steer, undamped) for rate, lateral, steer, undamped in log
              if rate > 0 and lateral > 0]
    assert len(toward) > 10
    assert all(steer < undamped for steer, undamped in toward)
    peak = max(steer for _, _, steer, _ in log)
    assert peak < max(steer for _, _, steer, _ in run_lane_correction(0.0))


def test_steer_is_clamped(no_smoothing):
    assert LaneController(config).update(est(lateral=1.0), 0.0, 1 / 30) == config.STEER_MAX


def test_smoothing_and_reset():
    ctrl = LaneController(config)
    first = ctrl.update(est(lateral=0.05), 0.0, 1 / 30)
    assert first == pytest.approx((1 - config.STEER_SMOOTH) * config.KP_LAT * 0.05)
    ctrl.reset()
    assert ctrl.update(est(lateral=None), 0.0, 1 / 30) == 0.0


def test_lost_lane_holds_last_steer(no_smoothing):
    ctrl = LaneController(config)
    last = ctrl.update(est(lateral=0.05), 0.0, 1 / 30)
    assert ctrl.update(est(lateral=None, heading=None, conf=0.0), 0.0, 1 / 30) == last
    assert ctrl.update(None, 0.0, 1 / 30) == last


# ---------------------------------------------------------------- turn controller

def test_turn_steer_direction_and_floor():
    moving = 30.0                                                  # deg/s, a pivot under way
    assert turn_steer(0.0, 90.0, moving, config) == config.TURN_MAX_STEER  # big error, capped
    small = config.TURN_TOL_DEG + 0.5                              # just outside the band
    assert turn_steer(0.0, small, moving, config) == config.TURN_MIN_STEER # floored
    assert turn_steer(0.0, -small, -moving, config) == -config.TURN_MIN_STEER
    assert turn_steer(0.0, config.TURN_TOL_DEG - 0.5, 0.0, config) == 0.0   # inside: let it stop
    assert turn_steer(10.0, 10.0, 0.0, config) == 0.0


def test_turn_steer_restarts_a_stopped_pivot():
    # Decision 044: pivot 1 stopped 7.1 deg short with steer 0.057 below the
    # mat's from-rest deadband (logs/run_20261213_200340) and timed out.
    # Stopped outside the band: at least TURN_BREAKAWAY_STEER, either way;
    # once turning again, back to P with the TURN_MIN_STEER floor.
    still = config.TURN_STALL_DPS - 0.1
    assert config.TURN_KP * 7.1 < config.TURN_BREAKAWAY_STEER <= config.TURN_MAX_STEER
    assert turn_steer(52.9, 60.0, 0.0, config) == config.TURN_BREAKAWAY_STEER
    assert turn_steer(52.9, 60.0, -still, config) == config.TURN_BREAKAWAY_STEER
    assert turn_steer(-52.9, -60.0, still, config) == -config.TURN_BREAKAWAY_STEER
    assert turn_steer(52.9, 60.0, config.TURN_STALL_DPS, config) == pytest.approx(config.TURN_KP * 7.1)
    assert turn_steer(0.0, 90.0, 0.0, config) == config.TURN_MAX_STEER     # a pivot's start: P already larger
    assert turn_steer(58.0, 60.0, 0.0, config) == 0.0                      # stopped in the band: done


def test_turn_done_settles_for_turn_settle_frames():
    # Decision 017: within TURN_TOL_DEG for TURN_SETTLE_FRAMES loops in a row.
    settled = 0
    for i in range(config.TURN_SETTLE_FRAMES - 1):
        done, settled = turn_done(88.5, 90.0, 0.0, settled, config)
        assert not done and settled == i + 1
    assert turn_done(88.5, 90.0, 0.0, settled, config) == (True, config.TURN_SETTLE_FRAMES)
    assert turn_done(80.0, 90.0, 0.0, settled, config) == (False, 0)      # swung out: starts again
    # Decision 026: inside the band but still swinging through it is not settled.
    assert turn_done(89.0, 90.0, config.TURN_SETTLE_MAX_DPS + 1, 2, config) == (False, 0)


def front_result(conf, heading):
    lane = FrontLaneObs(0.0, heading, conf, (), None, 0.0, 1)
    return FrontResult(np.zeros((2, 2, 3), np.uint8), lane, None, None, 100.0, 0.0, 1)


def test_lane_lined_up_needs_conf_and_a_small_heading_error():
    est = lambda conf, deg: LaneEstimate(0.0, None if deg is None else math.radians(deg), conf, 0.0)
    assert lane_lined_up(est(0.8, 5), 0.6, config)
    assert not lane_lined_up(est(0.5, 5), 0.6, config)                   # not confident
    assert not lane_lined_up(est(0.8, config.TURN_HANDOFF_DEG + 1), 0.6, config)
    assert not lane_lined_up(est(0.8, None), 0.6, config)
    assert not lane_lined_up(None, 0.6, config)
    assert lane_lined_up(front_result(0.8, math.radians(5)).lane, 0.6, config)   # FrontLaneObs too


def test_front_assist_needs_the_turn_nearly_done_and_the_line_for_settle_frames():
    good = LaneEstimate(0.0, math.radians(3), 0.9, 0.0)
    near, far = -90 + config.TURN_HANDOFF_DEG - 1, -90 + config.TURN_HANDOFF_DEG + 1
    run = 0
    for _ in range(config.TURN_SETTLE_FRAMES - 1):
        done, run = front_assist_done(near, -90, good, run, config)
        assert not done
    assert front_assist_done(near, -90, good, run, config) == (True, config.TURN_SETTLE_FRAMES)
    assert front_assist_done(far, -90, good, run, config) == (False, 0)          # too far from the target
    weak = LaneEstimate(0.0, 0.0, config.TURN_HANDOFF_CONF - 0.1, 0.0)
    assert front_assist_done(near, -90, weak, run, config) == (False, 0)         # one bad loop starts again


def test_vision_turn():
    assert vision_turn_steer(None, -1, config) == (-config.VISION_TURN_STEER, False)
    assert vision_turn_steer(front_result(0.8, math.radians(5)), 1, config)[1]
    assert not vision_turn_steer(front_result(0.8, math.radians(40)), 1, config)[1]
    assert not vision_turn_steer(front_result(0.2, 0.0), 1, config)[1]


def test_hold_steer():
    assert hold_steer(0.0, 10.0, config) == pytest.approx(config.HOLD_KP * 10)
    assert hold_steer(0.0, -1000.0, config) == -config.STEER_MAX


# ---------------------------------------------------------------- speed governor

def test_full_speed_when_confident_and_straight():
    assert target_speed(State.LANE_FOLLOW, est(conf=1.0), config) == config.CRUISE_SPEED


def test_lost_lane_slows_to_minimum_scale():
    speed = target_speed(State.LANE_FOLLOW, est(lateral=None, heading=None, conf=0.0), config)
    assert speed == pytest.approx(config.CRUISE_SPEED * config.SPEED_MIN_SCALE)


def test_heading_error_slows():
    speed = target_speed(State.APPROACH, est(heading=config.SPEED_HEADING_SLOW_RAD * 2), config)
    assert speed == pytest.approx(config.APPROACH_SPEED * config.SPEED_MIN_SCALE)


def test_cross_and_stopped_states():
    assert target_speed(State.CROSS, est(conf=0.0), config) == config.CROSS_SPEED
    assert target_speed(State.IDLE, est(), config) == 0.0


# ---------------------------------------------------------------- command

def test_stopped_states_send_zero():
    for state in (State.IDLE, State.DECIDE, State.STOP_HOLD, State.SAFE_STOP):
        assert drive_for_state(state, est(), None, None, LaneController(config), None, config) \
            == DriveCmd(0.0, 0.0)


def test_lane_state_uses_controller_and_imu_rate(no_smoothing):
    imu = ImuSample(0.0, 20.0, True, 3, 0.0, 0.0)
    with_imu = drive_for_state(State.LANE_FOLLOW, est(lateral=0.05), imu, None,
                               LaneController(config), None, config)
    no_imu = drive_for_state(State.LANE_FOLLOW, est(lateral=0.05), None, None,
                             LaneController(config), None, config)
    assert with_imu.steer < no_imu.steer
    assert no_imu.speed == config.CRUISE_SPEED


def test_lane_steer_keeps_inner_wheel_forward(no_smoothing):
    drive = drive_for_state(State.LANE_FOLLOW, est(lateral=1.0), None, None,
                            LaneController(config), None, config)
    assert drive.steer == pytest.approx(config.LANE_STEER_SPEED_RATIO * drive.speed)
    motors = mix(drive, config)
    assert motors.left >= 0 and motors.right > 0       # inner wheel never reverses (deadband lift capped)


def test_deadband_never_reverses_the_inner_wheel(monkeypatch):
    # At the arc limit (inner wheel just rolling) the deadband lift and trim
    # are capped; below it they apply in full; pivots are not capped.
    monkeypatch.setattr(config, "STEER_DEADBAND", 0.063)
    monkeypatch.setattr(config, "STEER_TRIM", {0.3: 0.02})
    for speed in (0.2, 0.3, 0.5):
        for sign in (1, -1):
            m = mix(DriveCmd(speed, sign * config.LANE_STEER_SPEED_RATIO * speed), config)
            assert min(m.left, m.right) >= 0
    # 0.05 steer + 0.02 trim (held above 0.3) + 0.063 deadband: well inside the cap
    assert mix(DriveCmd(0.5, 0.05), config).left == pytest.approx(0.5 - (0.05 + 0.02 + 0.063))
    pivot = mix(DriveCmd(0.0, 0.1), config)
    assert pivot.right - pivot.left == pytest.approx(2 * (0.1 + 0.063))


def test_turn_drives_by_its_phase():
    # Advance and diagonal: hold_steer on the phase's heading at APPROACH_SPEED;
    # pivots: turn_steer to it at TURN_SPEED; no fresh IMU: stopped pivoting.
    imu = ImuSample(5.0, 0.0, True, 3, 0.0, 0.0)
    turn = types.SimpleNamespace(paused=False, recovering=False, approach_hold=False, turn_phase="advance",
                                 turn_heading_deg=10.0)
    drive = lambda i=imu: drive_for_state(State.TURN, est(), i, turn, LaneController(config), None, config)
    assert drive() == DriveCmd(config.APPROACH_SPEED, hold_steer(5.0, 10.0, config))
    turn.turn_phase, turn.turn_heading_deg = "diagonal", 80.0
    assert drive() == DriveCmd(config.APPROACH_SPEED, hold_steer(5.0, 80.0, config))
    for phase in ("pivot1", "pivot"):
        turn.turn_phase = phase
        assert drive() == DriveCmd(config.TURN_SPEED, turn_steer(5.0, 80.0, 0.0, config))
        stopped_short = ImuSample(75.0, 0.0, True, 3, 0.0, 0.0)   # the yaw rate reaches turn_steer
        assert drive(stopped_short) == DriveCmd(config.TURN_SPEED, config.TURN_BREAKAWAY_STEER)
        assert drive(None) == DriveCmd(0.0, 0.0)


def test_cross_holds_the_road_direction():
    # Robot 5 deg right of the road (yaw + = left): steer left, at CROSS_SPEED.
    imu = ImuSample(-5.0, 0.0, True, 3, 0.0, 0.0)
    road = RoadYaw(0.0, 0.0, True)
    cmd = drive_for_state(State.CROSS, est(conf=0.0), imu, None, LaneController(config), None,
                          config, road)
    assert cmd.speed == config.CROSS_SPEED
    assert cmd.steer == pytest.approx(hold_steer(-5.0, 0.0, config)) and cmd.steer > 0
    for imu_, road_ in ((None, road), (imu, None), (imu, RoadYaw(0.0, 0.0, False)),
                        (ImuSample(-5.0, 0.0, False, 3, 0.0, 0.0), road)):
        cmd = drive_for_state(State.CROSS, est(), imu_, None, LaneController(config), None,
                              config, road_)
        assert cmd == DriveCmd(config.CROSS_SPEED, 0.0)


def test_approach_hold_steers_on_road_yaw(no_smoothing):
    # Decision 037: the behaviour latched the hold (a T-junction's lane gone
    # bad): hold_steer on road_yaw at APPROACH_SPEED, whatever the lane says.
    imu = ImuSample(-5.0, 0.0, True, 3, 0.0, 0.0)
    road = RoadYaw(0.0, 0.0, True)
    held = types.SimpleNamespace(paused=False, recovering=False, approach_hold=True)
    bad = est(lateral=-1.4, heading=1.1, conf=0.28)
    cmd = drive_for_state(State.APPROACH, bad, imu, held, LaneController(config), None, config, road)
    assert cmd == DriveCmd(config.APPROACH_SPEED, hold_steer(-5.0, 0.0, config)) and cmd.steer > 0
    lane_only = drive_for_state(State.APPROACH, bad, imu, held, LaneController(config), None, config, None)
    assert lane_only.speed == target_speed(State.APPROACH, bad, config)     # no road_yaw: lane control


def test_search_hold_steers_on_road_yaw_and_resets_the_lane_controller(no_smoothing):
    # Decision 059: SEARCH's hold drives at APPROACH_SPEED with hold_steer on
    # road_yaw (as APPROACH's hold); the pivot and the wait stand still; no
    # road_yaw: stopped. The lane controller is reset, so lane following
    # starts fresh when the lane is back.
    imu = ImuSample(-5.0, 0.0, True, 3, 0.0, 0.0)
    road = RoadYaw(0.0, 0.0, True)
    ctrl = LaneController(config)
    ctrl.update(est(lateral=0.1), 0.0, 1.0 / config.CONTROL_HZ, 0.3)
    hold = types.SimpleNamespace(paused=False, recovering=False, search_phase="hold")
    cmd = drive_for_state(State.SEARCH, est(conf=0.0), imu, hold, ctrl, None, config, road)
    assert cmd == DriveCmd(config.APPROACH_SPEED, hold_steer(-5.0, 0.0, config)) and cmd.steer > 0
    assert ctrl.update(est(), 0.0, 1.0 / config.CONTROL_HZ, 0.3) == 0.0      # no smoothing carried over
    assert drive_for_state(State.SEARCH, est(conf=0.0), imu, hold, ctrl, None, config, None) \
        == DriveCmd(0.0, 0.0)
    pivot = types.SimpleNamespace(paused=False, recovering=False, search_phase="pivot")
    assert drive_for_state(State.SEARCH, est(conf=0.0), imu, pivot, ctrl, None, config, road).speed \
        == config.TURN_SPEED
    wait = types.SimpleNamespace(paused=False, recovering=False, search_phase="wait")
    assert drive_for_state(State.SEARCH, est(conf=0.0), imu, wait, ctrl, None, config, road) == DriveCmd(0.0, 0.0)
    paused = types.SimpleNamespace(paused=True, recovering=False, search_phase="hold")
    assert drive_for_state(State.SEARCH, est(conf=0.0), imu, paused, ctrl, None, config, road) == DriveCmd(0.0, 0.0)


def test_judging_pause_stops_every_moving_state(no_smoothing):
    paused = types.SimpleNamespace(paused=True)
    for state in (State.LANE_FOLLOW, State.APPROACH, State.CROSS, State.REACQUIRE):
        cmd = drive_for_state(state, est(lateral=0.05), None, paused, LaneController(config),
                              None, config)
        assert cmd == DriveCmd(0.0, 0.0)
    moving = types.SimpleNamespace(paused=False, recovering=False, approach_hold=False)
    assert drive_for_state(State.APPROACH, est(), None, moving, LaneController(config), None,
                           config).speed > 0


# ---------------------------------------------------------------- mixer

@pytest.fixture
def uncorrected(monkeypatch):
    # The mixing arithmetic alone: no measured trim or deadband.
    monkeypatch.setattr(config, "STEER_TRIM", None)
    monkeypatch.setattr(config, "STEER_DEADBAND", 0.0)


def test_mix_straight_and_left(uncorrected):
    straight = mix(DriveCmd(0.5, 0.0), config)
    assert (straight.left, straight.right) == (0.5, 0.5)
    left = mix(DriveCmd(0.5, 0.2), config)
    assert left.left == pytest.approx(0.3) and left.right == pytest.approx(0.7)


def test_mix_pivot_and_rescale(uncorrected):
    pivot = mix(DriveCmd(0.0, 0.5), config)
    assert (pivot.left, pivot.right) == (-0.5, 0.5)
    fast = mix(DriveCmd(1.0, 0.5), config)
    assert fast.right == 1.0 and fast.left == pytest.approx(0.5 / 1.5)


@pytest.mark.parametrize("imu_s", [None, ImuSample(0.0, 30.0, False, 3, 0.0, 0.0)],
                         ids=["missing", "invalid"])
def test_missing_or_invalid_imu_steers_like_kd_yaw_zero(monkeypatch, no_smoothing, imu_s):
    # Lane following without a usable IMU = lane following with no damping.
    e = est(lateral=0.05, heading=0.05)
    without = drive_for_state(State.LANE_FOLLOW, e, imu_s, None,
                              LaneController(config), None, config).steer
    monkeypatch.setattr(config, "KD_YAW", 0.0)
    turning = ImuSample(0.0, 30.0, True, 3, 0.0, 0.0)
    kd_zero = drive_for_state(State.LANE_FOLLOW, e, turning, None,
                              LaneController(config), None, config).steer
    assert without == kd_zero


# ---------------------------------------------------------------- recovery from a knock

RECOVERING = types.SimpleNamespace(paused=False, recovering=True, approach_hold=False)     # Behaviour.step's decision
NOT_RECOVERING = types.SimpleNamespace(paused=False, recovering=False, approach_hold=False)


def test_knocked_off_pivots_back_toward_road():
    road = RoadYaw(yaw_deg=0.0, t_anchor=0.0, valid=True)
    pointing_right = ImuSample(-45.0, 0.0, True, 3, 0.0, 0.0)       # road is 45 deg to the left
    drive = drive_for_state(State.LANE_FOLLOW, est(conf=0.0), pointing_right, RECOVERING,
                            LaneController(config), None, config, road)
    assert drive.speed == 0.0 and drive.steer == pytest.approx(config.STEER_MAX)
    pointing_left = ImuSample(25.0, 0.0, True, 3, 0.0, 0.0)
    drive = drive_for_state(State.LANE_FOLLOW, est(conf=0.0), pointing_left, RECOVERING,
                            LaneController(config), None, config, road)
    assert drive.speed == 0.0 and drive.steer < -config.TURN_MIN_STEER + 1e-9


def test_pivot_back_only_when_the_behaviour_decided_it():
    # Decision 012: the recovery is decided once, in Behaviour.step;
    # drive_for_state does not test RECOVER_DEG itself.
    road = RoadYaw(yaw_deg=0.0, t_anchor=0.0, valid=True)
    far = ImuSample(-45.0, 0.0, True, 3, 0.0, 0.0)
    for behaviour in (NOT_RECOVERING, None):
        assert drive_for_state(State.LANE_FOLLOW, est(), far, behaviour, LaneController(config),
                               None, config, road).speed > 0.0


def test_small_heading_change_keeps_lane_following():
    road = RoadYaw(yaw_deg=0.0, t_anchor=0.0, valid=True)
    slightly = ImuSample(-10.0, 0.0, True, 3, 0.0, 0.0)
    drive = drive_for_state(State.LANE_FOLLOW, est(), slightly, NOT_RECOVERING,
                            LaneController(config), None, config, road)
    assert drive.speed > 0.0

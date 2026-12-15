"""Junctions in DRIVE (turn plan step 1; decisions 004, 005, 008, 009, 020):
APPROACH as a pass starts, DECIDE on reaching the PAUSE zone and resolved in
the same step, STOP_HOLD for a PAUSE sign, CROSS for STRAIGHT and for no
sign; TURN for LEFT and RIGHT (turn step 2, decisions 025, 026) and its
faults (turn step 3, decision 019). Scripted locations, then closed loop through main's control_step on
synthetic junction frames. No robot needed."""
import math
import os
import sys
import threading
import types

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
import main  # noqa: E402
from behavior.state_machine import Behaviour  # noqa: E402
from robot_types import Frame, ImuSample, LaneEstimate, RoadYaw, SignType, SignVote, State, UiCommand  # noqa: E402
from test_intersection_quiz import (B, ORDER, ROAD_AHEAD, loc, mid, run_quiz, strips_shown,  # noqa: E402
                                    whole_pass_strips)


def vote(sign):
    return SignVote(sign, None, 0.0) if sign is not None else None


def drive_step(beh, now, s=None, sign=None, commands=()):
    # One loop in DRIVE with the location for s and the voted sign.
    from test_intersection_quiz import lane
    from test_state_machine import imu
    return beh.step(None, None, lane(0.9, now), ROAD_AHEAD, vote(sign), imu(t=now), list(commands), False,
                    now, loc(s) if s != "none" else None)


@pytest.fixture
def flags():
    return threading.Event(), threading.Event(), threading.Event()   # signs, exposure, drift


@pytest.fixture
def drive(flags):
    beh = Behaviour(config, *flags)
    drive_step(beh, 0.0, commands=[UiCommand.START])
    assert drive_step(beh, 0.03) == State.LANE_FOLLOW
    return beh


def to_pause_zone(beh, sign, t=1.0):
    # LANE_FOLLOW -> APPROACH in READ_SIGN, then the step that reaches PAUSE.
    assert drive_step(beh, t, mid(1), sign) == State.APPROACH
    return drive_step(beh, t + 0.03, mid(2), sign)


# ---------------------------------------------------------------- scripted

def test_straight_crosses_in_the_same_step(drive):
    # STRAIGHT -> CROSS (005).
    sign = SignType.STRAIGHT
    assert to_pause_zone(drive, sign) == State.CROSS          # no loop in DECIDE (020)
    assert not drive.paused                                   # no judging pause in DRIVE
    assert drive_step(drive, 2.0, mid(4), sign) == State.CROSS
    assert drive_step(drive, 2.5, B[5] + 0.02, sign) == State.REACQUIRE


@pytest.mark.parametrize("sign", [SignType.NONE, None])
def test_no_sign_turns_right_in_the_same_step(drive, sign):
    # NONE or no vote -> DEFAULT_ACTION, RIGHT (decision 042).
    assert config.DEFAULT_ACTION == "RIGHT"
    assert to_pause_zone(drive, sign) == State.TURN           # no loop in DECIDE (020)
    assert drive.yaw_target_deg == drive._road_deg - config.TURN_ANGLE_DEG   # right: clockwise


def test_pause_holds_then_crosses(drive, flags):
    assert to_pause_zone(drive, SignType.PAUSE) == State.STOP_HOLD
    t0 = 1.03
    assert drive_step(drive, t0 + config.STOP_HOLD_S - 0.05, mid(2), SignType.PAUSE) \
        == State.STOP_HOLD
    assert flags[2].is_set()                                  # still: gyro drift measured
    # Pause served: DECIDE again in the same step; the PAUSE vote doesn't hold it again.
    assert drive_step(drive, t0 + config.STOP_HOLD_S, mid(2), SignType.PAUSE) == State.CROSS
    assert not flags[2].is_set()


def test_the_next_junction_pauses_again(drive):
    to_pause_zone(drive, SignType.PAUSE)
    drive_step(drive, 1.03 + config.STOP_HOLD_S, mid(2), SignType.PAUSE)
    t = 5.0
    drive_step(drive, t, B[5] + 0.02)
    for _ in range(config.REACQUIRE_FRAMES):
        t += 0.03
        state = drive_step(drive, t, B[5] + 0.05)
    assert state == State.LANE_FOLLOW
    drive_step(drive, t + 0.03, None)                         # pass over
    assert to_pause_zone(drive, SignType.PAUSE, t + 1.0) == State.STOP_HOLD


def approach_step(beh, now, s, lateral=0.0, heading=0.0, conf=0.9, imu_ok=True):
    # One DRIVE loop with this fused lane (lateral None: no measurement).
    from test_state_machine import imu
    sample = imu(t=now) if imu_ok else ImuSample(0.0, 0.0, False, 3, 0.0, now)
    return beh.step(None, None, LaneEstimate(lateral, heading, conf, now), ROAD_AHEAD, None,
                    sample, [], False, now, loc(s))


def test_a_weak_lane_on_the_approach_holds_road_yaw_to_the_junction(drive, capsys):
    # run_20261209_231454, the T-junction: lane conf 0.28 or 0 from s -0.88
    # with impossible readings. Decision 037: latched below LANE_CONF_WARN,
    # held through a recovering lane and a lost one, cleared when APPROACH ends.
    assert approach_step(drive, 1.0, mid(1)) == State.APPROACH
    approach_step(drive, 1.03, mid(1))
    assert not drive.approach_hold
    approach_step(drive, 1.06, mid(1), lateral=-1.4, heading=1.1, conf=0.28)
    assert drive.approach_hold
    assert "APPROACH: holding road_yaw (lane conf 0.28)" in capsys.readouterr().out
    approach_step(drive, 1.09, mid(1), conf=0.9)
    assert drive.approach_hold                                   # latched
    t = 1.09
    while t < 1.09 + 2 * config.LANE_LOST_TIMEOUT_S:
        t += 0.03
        assert approach_step(drive, t, mid(1), lateral=None, heading=None, conf=0.0) == State.APPROACH
    assert approach_step(drive, t + 0.03, mid(2)) == State.TURN   # no sign: DEFAULT_ACTION (042)
    assert not drive.approach_hold


def test_no_approach_hold_without_a_valid_imu(drive):
    assert approach_step(drive, 1.0, mid(1)) == State.APPROACH
    approach_step(drive, 1.03, mid(1), lateral=-1.4, heading=1.1, conf=0.28, imu_ok=False)
    assert not drive.approach_hold                               # lane control, as before


# ---------------------------------------------------------------- turns (turn step 2, decision 025)

ROAD = RoadYaw(yaw_deg=12.0, t_anchor=0.0, valid=True)


def turn_step(beh, now, s, yaw, sign=None, road=ROAD, speed=0.9, heading="ok", lane_e=None, side=None):
    # One DRIVE loop in a turn: location at s (with a learned speed, m/s per
    # unit, or None), IMU at yaw; heading "invalid" (valid = False) or
    # "missing" (no sample) for the IMU faults. lane_e: the front lane
    # (default: confident and lined up); side: the SideResult (default none).
    from dataclasses import replace
    from test_intersection_quiz import lane
    imu = ImuSample(yaw, 0.0, heading != "invalid", 3, 0.0, now) if heading != "missing" else None
    location = replace(loc(s), speed_mps_per_unit=speed) if s != "none" else None
    lane_e = lane(0.9, now) if lane_e is None else lane_e
    return beh.step(None, side, lane_e, road, vote(sign), imu, [], False, now, location)


def settle(beh, t, s, yaw, loops=None):
    # Loops at a steady yaw; returns the time after them.
    for _ in range(loops or config.TURN_SETTLE_FRAMES):
        t += 0.03
        turn_step(beh, t, s, yaw)
    return t


def start_turn(drive, sign):
    turn_step(drive, 1.0, mid(1), ROAD.yaw_deg, sign)
    assert turn_step(drive, 1.03, mid(2), ROAD.yaw_deg, sign) == State.TURN   # DECIDE, same step
    assert drive.turn_phase == "advance" and drive.turn_heading_deg == ROAD.yaw_deg
    return 1.03


def test_right_turn_pivots_once_at_the_centre(drive):
    start_turn(drive, SignType.RIGHT)
    target = ROAD.yaw_deg - config.TURN_ANGLE_DEG
    assert drive.yaw_target_deg == target
    turn_step(drive, 1.5, config.TURN_PIVOT_S_M - 0.02, ROAD.yaw_deg)
    assert drive.turn_phase == "advance"
    turn_step(drive, 2.0, config.TURN_PIVOT_S_M + 0.005, ROAD.yaw_deg)
    assert (drive.turn_phase, drive.turn_heading_deg) == ("pivot", target)
    t = settle(drive, 2.0, 0.0, target + 2.0, config.TURN_SETTLE_FRAMES - 1)   # inside, not yet settled
    t = settle(drive, t, 0.0, target - 4.0, 1)                                 # swung out: starts again
    assert drive.state == State.TURN
    t = settle(drive, t, 0.0, target - 1.0, config.TURN_SETTLE_FRAMES - 1)
    assert drive.state == State.TURN and drive.turn_finished is None
    assert turn_step(drive, t + 0.03, 0.0, target - 1.0) == State.REACQUIRE
    assert drive.turn_finished == -1                          # main turns road_yaw with it
    assert drive.turn_phase is None and drive.yaw_target_deg is None


@pytest.mark.parametrize("speed,source", [(0.9, "learned"), (None, "fallback")])
def test_left_turn_two_stages(drive, capsys, speed, source):
    # Decision 025: pivot to TURN_LEFT_PIVOT1_DEG at TURN_LEFT_PIVOT1_S_M,
    # the timed diagonal along it, then the last pivot to the target.
    start_turn(drive, SignType.LEFT)
    first = ROAD.yaw_deg + config.TURN_LEFT_PIVOT1_DEG
    target = ROAD.yaw_deg + config.TURN_ANGLE_DEG
    turn_step(drive, 1.5, config.TURN_LEFT_PIVOT1_S_M - 0.02, ROAD.yaw_deg)
    assert drive.turn_phase == "advance"
    turn_step(drive, 2.0, config.TURN_LEFT_PIVOT1_S_M + 0.005, ROAD.yaw_deg)
    assert (drive.turn_phase, drive.turn_heading_deg) == ("pivot1", first)
    t = 2.0
    for _ in range(config.TURN_SETTLE_FRAMES):
        t += 0.03
        turn_step(drive, t, -0.2, first + 1.0, speed=speed)
    assert (drive.turn_phase, drive.turn_heading_deg) == ("diagonal", first)
    mps = speed or config.TURN_SPEED_FALLBACK_MPS_PER_UNIT
    duration = config.TURN_LEFT_DIAGONAL_M / (mps * config.APPROACH_SPEED)
    out = capsys.readouterr().out
    assert f"({source})" in out and f"in {duration:.2f} s" in out
    turn_step(drive, t + duration - 0.05, "none", first)      # s lost in the diagonal: no matter
    assert drive.turn_phase == "diagonal"
    turn_step(drive, t + duration + 0.01, "none", first)
    assert (drive.turn_phase, drive.turn_heading_deg) == ("pivot", target)
    t = settle(drive, t + duration + 0.01, "none", target - 1.0, config.TURN_SETTLE_FRAMES - 1)
    assert turn_step(drive, t + 0.03, "none", target - 1.0) == State.REACQUIRE
    assert drive.turn_finished == 1


def test_diagonal_over_its_time_limit_stops(drive):
    start_turn(drive, SignType.LEFT)
    turn_step(drive, 2.0, config.TURN_LEFT_PIVOT1_S_M + 0.01, ROAD.yaw_deg)
    first = ROAD.yaw_deg + config.TURN_LEFT_PIVOT1_DEG
    slow = config.TURN_LEFT_DIAGONAL_M / (config.TURN_DIAGONAL_MAX_S + 1.0) / config.APPROACH_SPEED
    t = 2.0
    for _ in range(config.TURN_SETTLE_FRAMES):
        t += 0.03
        state = turn_step(drive, t, -0.2, first, speed=slow)
    assert state == State.SAFE_STOP and drive.stop_reason == "diagonal over its time limit"


@pytest.mark.parametrize("sign,s,reason", [(SignType.LEFT, config.TURN_LEFT_PIVOT1_S_M, "first pivot timeout"),
                                           (SignType.RIGHT, config.TURN_PIVOT_S_M, "turn timeout")])
def test_a_pivot_that_never_settles_times_out(drive, sign, s, reason):
    start_turn(drive, sign)
    turn_step(drive, 2.0, s + 0.01, ROAD.yaw_deg)
    assert turn_step(drive, 2.0 + config.TURN_TIMEOUT_S - 0.05, s + 0.01, ROAD.yaw_deg) == State.TURN
    assert turn_step(drive, 2.0 + config.TURN_TIMEOUT_S + 0.05, s + 0.01, ROAD.yaw_deg) == State.SAFE_STOP
    assert drive.stop_reason == reason


def test_last_pivot_settles_near_the_deadband_without_hunting():
    # The left turn's last pivot is only 90 - TURN_LEFT_PIVOT1_DEG (30 deg):
    # turn_steer starts at TURN_KP x 30 and falls to TURN_MIN_STEER near the
    # target. Every command it can give reaches the wheels above
    # MOTOR_DEADBAND (mix's STEER_DEADBAND lift, then the Sabertooth's own
    # lift), and on the robot model (tools/lane_sim Plant: STEER_DEADBAND,
    # dead time, the pivot's fitted lag and rate limit) it settles within
    # TURN_TIMEOUT_S, the steer changing sign at most once.
    from control.mixer import mix
    from control.turn_controller import turn_done, turn_steer
    from robot_types import DriveCmd
    from tools.lane_sim import Plant
    from hal.sabertooth import SabertoothDriver
    lift = SabertoothDriver._with_deadband
    driver = types.SimpleNamespace(cfg=config)
    moving = config.TURN_STALL_DPS + 10.0   # deg/s: the TURN_MIN_STEER floor, not the breakaway one
    for error in (15.0, 5.0, config.TURN_TOL_DEG + 0.5):   # through to the floor, outside the band
        wheel = mix(DriveCmd(config.TURN_SPEED, turn_steer(0.0, error, moving, config)), config).right
        assert lift(driver, wheel) > config.MOTOR_DEADBAND and wheel > 0
    dt = 1.0 / config.CONTROL_HZ
    plant, yaw, rate, target, settled, signs = Plant(config, dt), 0.0, 0.0, 90.0 - config.TURN_LEFT_PIVOT1_DEG, 0, []
    for i in range(int(config.TURN_TIMEOUT_S * config.CONTROL_HZ)):
        steer = turn_steer(yaw, target, rate, config)
        done, settled = turn_done(yaw, target, rate, settled, config)
        if done:
            break
        if steer:
            signs.append(steer > 0)
        rate = plant.step(mix(DriveCmd(config.TURN_SPEED, steer), config), config.TURN_SPEED)
        yaw += rate * dt
    assert done, f"not settled in {config.TURN_TIMEOUT_S} s (yaw {yaw:.1f})"
    assert sum(a != b for a, b in zip(signs, signs[1:])) <= 1


def test_no_road_direction_stops_the_turn(drive):
    unanchored = RoadYaw(yaw_deg=0.0, t_anchor=0.0, valid=False)
    turn_step(drive, 1.0, mid(1), 0.0, SignType.LEFT, unanchored)
    assert turn_step(drive, 1.03, mid(2), 0.0, SignType.LEFT, unanchored) == State.SAFE_STOP
    assert drive.stop_reason == "no road direction"


def test_advance_is_capped(drive):
    t_entry = start_turn(drive, SignType.RIGHT)
    assert turn_step(drive, t_entry + config.TURN_ADVANCE_MAX_S - 0.05, -0.3, ROAD.yaw_deg) \
        == State.TURN
    assert turn_step(drive, t_entry + config.TURN_ADVANCE_MAX_S + 0.05, -0.3, ROAD.yaw_deg) \
        == State.SAFE_STOP
    assert drive.stop_reason == "advance did not reach the junction centre"


@pytest.mark.parametrize("lost", ["none", None])            # no LocationObs; the pass ended
def test_losing_the_junction_position_in_the_advance_stops(drive, lost):
    t = start_turn(drive, SignType.RIGHT)
    assert turn_step(drive, t + 0.03, lost, ROAD.yaw_deg) == State.SAFE_STOP
    assert drive.stop_reason == "junction position lost"


def left_turn_to(drive, phase):
    # A left turn up to the start of phase, its yaw on that phase's heading.
    # Returns the time of the last loop.
    t = start_turn(drive, SignType.LEFT)
    if phase == "advance":
        return t
    t = 2.0
    turn_step(drive, t, config.TURN_LEFT_PIVOT1_S_M + 0.005, ROAD.yaw_deg)
    if phase == "pivot1":
        return t
    t = settle(drive, t, -0.2, drive.turn_heading_deg)
    if phase == "diagonal":
        return t
    t += config.TURN_LEFT_DIAGONAL_M / (0.9 * config.APPROACH_SPEED) + 0.01
    turn_step(drive, t, -0.1, drive.turn_heading_deg)
    return t


@pytest.mark.parametrize("phase", ["advance", "pivot1", "diagonal", "pivot"])
@pytest.mark.parametrize("heading", ["invalid", "missing"])
def test_unusable_heading_stops_every_turn_phase_and_never_finishes(drive, phase, heading):
    # Decision 019: SAFE_STOP "IMU invalid", even with the yaw on the
    # phase's heading, where a usable IMU would settle the pivot.
    t = left_turn_to(drive, phase)
    assert drive.turn_phase == phase
    assert turn_step(drive, t + 0.03, -0.1, drive.turn_heading_deg, heading=heading) \
        == State.SAFE_STOP
    assert drive.stop_reason == "IMU invalid" and drive.turn_finished is None


def test_stop_cancels_a_turn(drive):
    t = left_turn_to(drive, "pivot1")
    assert drive_step(drive, t + 0.03, -0.1, commands=[UiCommand.STOP]) == State.IDLE
    assert drive.turn_phase is None and drive.turn_direction is None
    assert drive.stop_reason is None


# ---------------------------------------------------------------- REACQUIRE (turn step 4, decision 006)

NEW_ROAD = RoadYaw(yaw_deg=ROAD.yaw_deg - config.TURN_ANGLE_DEG, t_anchor=0.0, valid=True)


def reacquire_step(beh, now, yaw, road=NEW_ROAD, heading_deg=0.0, conf=0.9, imu=None):
    # One REACQUIRE loop after the pass: IMU at yaw (or the sample given),
    # the lane at conf with its heading error, road_yaw as main passes it
    # (after a right turn: turned with after_turn).
    imu = imu if imu is not None else ImuSample(yaw, 0.0, True, 3, 0.0, now)
    lane_e = LaneEstimate(0.0, math.radians(heading_deg), conf, now)
    return beh.step(None, None, lane_e, road, None, imu, [], False, now, None)


def right_turn_to_reacquire(drive):
    # A right turn through to REACQUIRE; returns the time of its last loop.
    start_turn(drive, SignType.RIGHT)
    turn_step(drive, 2.0, config.TURN_PIVOT_S_M + 0.005, ROAD.yaw_deg)
    t = settle(drive, 2.0, 0.0, NEW_ROAD.yaw_deg)
    assert drive.state == State.REACQUIRE
    return t


def reacquire_loops(beh, t, loops, *args, **kwargs):
    # loops REACQUIRE steps 0.03 s apart; returns (last state, time).
    for _ in range(loops):
        t += 0.03
        state = reacquire_step(beh, t, *args, **kwargs)
    return state, t


def test_handoff_after_a_turn_needs_the_new_road_heading(drive):
    t = right_turn_to_reacquire(drive)
    state, t = reacquire_loops(drive, t, config.REACQUIRE_FRAMES - 1, NEW_ROAD.yaw_deg + 5.0)
    assert state == State.REACQUIRE and drive.reacquire_s == pytest.approx(0.12)
    state, t = reacquire_loops(drive, t, 1, NEW_ROAD.yaw_deg + 5.0)
    assert state == State.LANE_FOLLOW and drive.reacquire_s == pytest.approx(0.15)


def test_handoff_after_cross_needs_the_road_heading(drive):
    assert to_pause_zone(drive, SignType.STRAIGHT) == State.CROSS
    assert drive_step(drive, 2.0, B[5] + 0.02) == State.REACQUIRE
    state, _ = reacquire_loops(drive, 2.0, config.REACQUIRE_FRAMES, -4.0, ROAD_AHEAD)
    assert state == State.LANE_FOLLOW


@pytest.mark.parametrize("off", [config.TURN_HANDOFF_DEG + 2.0, config.TURN_ANGLE_DEG])
def test_a_confident_lane_facing_the_wrong_way_is_the_wrong_branch(drive, off):
    t = right_turn_to_reacquire(drive)
    state, t = reacquire_loops(drive, t, config.REACQUIRE_FRAMES - 1, NEW_ROAD.yaw_deg + off)
    assert state == State.REACQUIRE
    state, t = reacquire_loops(drive, t, 1, NEW_ROAD.yaw_deg + off)
    assert state == State.SAFE_STOP and drive.stop_reason == "wrong branch"


def test_a_lane_at_too_steep_an_angle_is_no_handoff(drive):
    t = right_turn_to_reacquire(drive)
    steep = config.TURN_HANDOFF_DEG + 2.0
    state, _ = reacquire_loops(drive, t, 2 * config.REACQUIRE_FRAMES, NEW_ROAD.yaw_deg, heading_deg=steep)
    assert state == State.REACQUIRE                           # nor a wrong branch: the lane isn't right


@pytest.mark.parametrize("unusable", ["invalid", "stale", "no road"])
def test_unusable_heading_refuses_the_handoff_until_the_timeout(drive, unusable):
    t0 = right_turn_to_reacquire(drive)
    def loop(t):
        imu = {"invalid": ImuSample(NEW_ROAD.yaw_deg, 0.0, False, 3, 0.0, t),
               "stale": ImuSample(NEW_ROAD.yaw_deg, 0.0, True, 3, 0.0, t - 1.0)}.get(unusable)
        road = RoadYaw(0.0, 0.0, False) if unusable == "no road" else NEW_ROAD
        return reacquire_step(drive, t, NEW_ROAD.yaw_deg, road, imu=imu)
    t = t0
    while t < t0 + config.REACQUIRE_TIMEOUT_S - 0.05:
        t += 0.03
        assert loop(t) == State.REACQUIRE
    assert loop(t0 + config.REACQUIRE_TIMEOUT_S + 0.05) == State.SAFE_STOP
    assert drive.stop_reason == "lane not reacquired"


def test_reacquire_times_out_in_drive_on_a_weak_lane(drive):
    t0 = right_turn_to_reacquire(drive)
    weak = config.REACQUIRE_CONF - 0.1
    assert reacquire_step(drive, t0 + config.REACQUIRE_TIMEOUT_S - 0.05, NEW_ROAD.yaw_deg, conf=weak) \
        == State.REACQUIRE
    assert reacquire_step(drive, t0 + config.REACQUIRE_TIMEOUT_S + 0.05, NEW_ROAD.yaw_deg, conf=weak) \
        == State.SAFE_STOP
    assert drive.stop_reason == "lane not reacquired"


def test_a_pass_first_seen_past_pause_still_decides(drive):
    # The pass is first placed in ENTERING: APPROACH, then DECIDE on the next
    # step (never straight to CROSS, which would skip the sign).
    assert drive_step(drive, 1.0, mid(3), SignType.PAUSE) == State.APPROACH
    assert drive_step(drive, 1.03, mid(3), SignType.PAUSE) == State.STOP_HOLD


def test_losing_the_pass_on_approach(drive):
    drive_step(drive, 1.0, mid(1))
    assert drive_step(drive, 1.03, "none") == State.LANE_FOLLOW


def test_stop_during_stop_hold(drive):
    to_pause_zone(drive, SignType.PAUSE)
    assert drive_step(drive, 1.5, mid(2), SignType.PAUSE, [UiCommand.STOP]) == State.IDLE


# ---------------------------------------------------------------- sign reading (decisions 024, 038)

def cross_to_continue(beh, t, sign=SignType.STRAIGHT):
    # Through a junction on CROSS (or a PAUSE served) and back to
    # LANE_FOLLOW in its CONTINUE zone; returns the time.
    to_pause_zone(beh, sign, t)
    if beh.state == State.STOP_HOLD:
        t += config.STOP_HOLD_S + 0.1
        assert drive_step(beh, t, mid(2)) == State.CROSS
    t += 1.0
    drive_step(beh, t, B[5] + 0.02)
    for _ in range(config.REACQUIRE_FRAMES):
        t += 0.03
        state = drive_step(beh, t, B[5] + 0.05)
    assert state == State.LANE_FOLLOW
    return t


def test_signs_read_for_the_junction_ahead(drive, flags):
    # Between passes and in an undecided pass until DECIDE; off through the
    # junction; on again in LANE_FOLLOW once past it, for the next one.
    signs = flags[0]
    drive_step(drive, 1.0, "none")
    assert not signs.is_set()                                  # no location at all
    drive_step(drive, 1.05, None)
    assert drive.state == State.LANE_FOLLOW and signs.is_set() # between passes
    drive_step(drive, 1.1, -1.34)
    assert signs.is_set()                                      # a pass, before READ_SIGN
    drive_step(drive, 1.3, mid(1), SignType.STRAIGHT)
    assert drive.state == State.APPROACH and signs.is_set()
    drive_step(drive, 1.4, mid(2))                             # DECIDE -> CROSS
    assert drive.state == State.CROSS and not signs.is_set()
    drive_step(drive, 2.4, B[5] + 0.02)
    assert drive.state == State.REACQUIRE and not signs.is_set()
    t = 2.4
    for _ in range(config.REACQUIRE_FRAMES):
        t += 0.03
        drive_step(drive, t, B[5] + 0.05)
    assert drive.state == State.LANE_FOLLOW and signs.is_set() # past the junction: the next one's


def test_a_sign_read_past_the_junction_is_the_next_ones(drive):
    # run_20261209_233423: the sign after the T-junction is readable from
    # about -1.5, in the last pass's CONTINUE; it leaves the view at -1.17.
    t = cross_to_continue(drive, 1.0)
    drive_step(drive, t + 0.03, B[5] + 0.10, SignType.RIGHT)
    drive_step(drive, t + 0.06, None)                          # the last pass ends
    drive_step(drive, t + 0.09, -1.30, None)                   # the next starts; the voter has dropped it
    assert to_pause_zone(drive, None, t + 0.2) == State.TURN


def test_a_late_pass_reads_from_its_start(drive, flags):
    # 211613's pass started at -1.05: reading starts with it.
    drive_step(drive, 1.0, -1.05)
    assert flags[0].is_set()


def test_the_sign_is_held_after_the_voter_drops_it(drive):
    # The voter clears SIGN_CLEAR_FRAMES after the sign leaves the view,
    # before DECIDE; the pass's sign is held. A NONE vote doesn't replace it.
    drive_step(drive, 1.0, -1.2, SignType.PAUSE)
    drive_step(drive, 1.1, -1.0, None)
    drive_step(drive, 1.2, mid(1), SignType.NONE)
    assert to_pause_zone(drive, None, 1.3) == State.STOP_HOLD
    # and through the DECIDE after STOP_HOLD: pause served -> CROSS
    assert drive_step(drive, 1.33 + config.STOP_HOLD_S, mid(2)) == State.CROSS


def test_the_held_sign_outlives_a_lost_pass(drive):
    drive_step(drive, 1.0, -1.2, SignType.PAUSE)
    drive_step(drive, 1.1, None)                               # pass lost, then found again
    assert to_pause_zone(drive, None, 1.2) == State.STOP_HOLD


def test_a_used_sign_is_not_carried_to_the_next_junction(drive):
    t = cross_to_continue(drive, 1.0, SignType.PAUSE)          # PAUSE served, then CROSS
    drive_step(drive, t + 0.03, None)
    assert to_pause_zone(drive, None, t + 1.0) == State.TURN   # no sign: DEFAULT_ACTION (042)


def test_a_new_run_clears_the_held_sign(drive):
    drive_step(drive, 1.0, -1.2, SignType.PAUSE)
    drive_step(drive, 1.1, -1.1, commands=[UiCommand.STOP])
    drive_step(drive, 1.2, -1.1, commands=[UiCommand.START])
    drive_step(drive, 1.25, -1.1)
    assert to_pause_zone(drive, None, 1.3) == State.TURN       # not STOP_HOLD: DEFAULT_ACTION (042)


def test_quiz_reads_signs_through_the_run():
    flags = threading.Event(), threading.Event()
    beh = Behaviour(config, *flags)
    drive_step(beh, 0.0, commands=[UiCommand.MODE_INTERSECTION, UiCommand.START])
    drive_step(beh, 0.03, "none")
    assert beh.state == State.LANE_FOLLOW and flags[0].is_set()


# ---------------------------------------------------------------- closed loop

class FixedVoter:
    # A SignVoter stand-in that has decided on one sign, for its first
    # `loops` loops of reading (None: always), then drops it as the real
    # voter does once the sign has left the view.
    def __init__(self, sign, loops=None):
        self.sign, self.loops, self.calls = sign, loops, 0

    def add(self, obs):
        pass

    def reset(self):
        pass

    def decided(self):
        self.calls += 1
        return vote(self.sign) if self.loops is None or self.calls <= self.loops else None


def test_drive_run_crosses_a_straight_junction(capsys, tmp_path):
    # DRIVE shows and prints each zone as the quiz does, with no judging
    # pause, and speaks Entering and Exiting (decision 052).
    import queue
    from test_main import drain
    from test_operator import ready
    ui_q = queue.Queue()
    zones, states, s_end, paused = run_quiz(-1.6, 40.0, capsys, mode=UiCommand.MODE_DRIVE,
                                            voter=FixedVoter(SignType.STRAIGHT), ui_q=ui_q)
    assert states[:4] == [State.LANE_FOLLOW, State.APPROACH, State.CROSS, State.REACQUIRE]
    assert State.SAFE_STOP not in states and State.IDLE not in states
    assert paused == 0 and s_end >= config.LOCATION_PASS_END_M
    out = capsys.readouterr().out
    assert "DECIDE: STRAIGHT" in out
    reported = [line.split("  (")[0] for line in out.splitlines() if line.startswith("Zone: ")]
    assert reported == [f"Zone: {config.ZONE_PHRASES[z.name]}" for z in ORDER[1:]]
    packets = drain(ui_q)
    assert strips_shown(packets) == whole_pass_strips()             # the banner's strip
    ann, player = ready(tmp_path)
    for p in packets:
        ann.update(p, p.t)
    for t in range(10):
        ann.update(packets[-1], packets[-1].t + 1 + t)          # let the last phrase play
    # decision 052: only Entering and Exiting are spoken in DRIVE, neither replaced,
    # without "intersection" (060); what it does (decision 045): straight on as it
    # drives; the lane back is silent (056)
    assert [p for p in player.played if not p.startswith("sign_")] == \
        ["state_CROSS", "drive_zone_ENTERING", "drive_zone_EXITING"]


def test_drive_run_pauses_at_the_pause_zone_then_crosses(capsys):
    zones, states, s_end, paused = run_quiz(-1.6, 40.0, capsys, mode=UiCommand.MODE_DRIVE,
                                            voter=FixedVoter(SignType.PAUSE))
    assert states[:5] == [State.LANE_FOLLOW, State.APPROACH, State.STOP_HOLD, State.CROSS,
                          State.REACQUIRE]
    assert State.SAFE_STOP not in states and s_end >= config.LOCATION_PASS_END_M
    pause_s = next(s for zone, s in zones if zone.name == "PAUSE")
    assert pause_s == pytest.approx(B[1], abs=0.03)           # stops where the PAUSE zone starts
    out = capsys.readouterr().out
    assert "DECIDE: PAUSE" in out and "DECIDE: STRAIGHT" in out    # PAUSE served, then on


def test_drive_run_holds_a_sign_seen_only_early(capsys):
    # The sign is voted for its first 10 loops of reading (about 0.1 m at
    # -1.3 m), then lost: DECIDE still pauses.
    voter = FixedVoter(SignType.PAUSE, loops=10)
    zones, states, s_end, _ = run_quiz(-1.6, 40.0, capsys, mode=UiCommand.MODE_DRIVE, voter=voter)
    assert State.STOP_HOLD in states and State.SAFE_STOP not in states
    assert voter.calls > 10                                    # it was read on past the drop
    assert "DECIDE: PAUSE" in capsys.readouterr().out


@pytest.mark.parametrize("second, action", [(None, "RIGHT"), (SignType.STRAIGHT, "STRAIGHT")])
def test_stop_then_start_clears_the_last_runs_sign_pass_and_road(capsys, second, action):
    # Station 4: one junction per run, then STOP (R1) and the robot is carried
    # back. The next run keeps nothing of the last: not its held LEFT (with no
    # sign read now, DEFAULT_ACTION turns right), not its pass, not its road
    # direction.
    from test_intersection_quiz import MPS_PER_UNIT, junction_scene, make_quiz_system, process_front_frame
    from test_state_machine import imu
    voter = FixedVoter(SignType.LEFT)
    sys_ = make_quiz_system(voter)
    sys_.imu = object()                                        # an IMU is fitted
    clock = {"t": 1.0, "s": -1.6, "seq": 0}

    def loop(commands=()):
        clock["t"] += 1.0 / config.CONTROL_HZ
        clock["seq"] += 1
        for command in commands:
            sys_.commands.put(command)
        frame = Frame(junction_scene(clock["s"]), clock["t"], clock["seq"], "front")
        sys_.front_slot.set(process_front_frame(frame, False, config))
        sys_.imu_slot.set(imu(t=clock["t"]))
        main.control_step(sys_, clock["t"])
        clock["s"] += sys_.last_drive.speed * MPS_PER_UNIT / config.CONTROL_HZ
        return sys_.behaviour

    beh = loop([UiCommand.START])
    while beh.state != State.APPROACH:
        beh = loop()
    assert beh._pass_sign.sign == SignType.LEFT and beh.location.dist_to_centre_m is not None
    assert sys_.road_yaw.get().valid
    assert loop([UiCommand.STOP]).state == State.IDLE
    voter.sign, clock["s"] = second, -1.6                      # a new sign (or none); carried back
    voter.loops = None if second is not None else 0
    capsys.readouterr()
    beh = loop([UiCommand.START])
    assert beh.state == State.LANE_FOLLOW and beh._pass_sign is None
    assert sys_.locator.s is None and not sys_.road_yaw.get().valid
    while beh.state in (State.LANE_FOLLOW, State.APPROACH):
        beh = loop()
    assert f"DECIDE: {action}" in capsys.readouterr().out


ESTIMATE_SHORT_M = 0.08    # the location estimate reads this much short near the centre (TURN_PIVOT_S_M)
LEFT_PIVOT1_SHORT_M = 0.01 # ... and at the left turn's pivot 1 (decision 039: the axle 22 cm before the line at s -0.23)


def run_turn(sign, seconds=30.0, short_m=ESTIMATE_SHORT_M, pivot1_err_deg=0.0, diagonal_factor=1.0,
             turn_err_deg=0.0, start_x=-1.6, drive_on_s=0.0, mode=UiCommand.MODE_DRIVE):
    # Closed loop through main.control_step on the measured robot model: the
    # camera sees the junction from the robot's true position and heading,
    # with the estimate short_m short; the IMU reads the true yaw (plus
    # pivot1_err_deg until pivot 1 settles: a settle error, and turn_err_deg through
    # the whole turn: a road_yaw error); yaw follows
    # tools/lane_sim's Plant; it moves along its heading at the commanded
    # speed (times diagonal_factor in the diagonal). Runs until REACQUIRE
    # starts, then drive_on_s more (on along the new road). mode: the run
    # mode's UiCommand. Returns (states, phases seen, poses [(x, y, yaw)], system):
    # x along the old road from the centre, y to its left, yaw + = left.
    import main
    from perception.pipeline import process_front_frame
    from robot_types import Frame, ImuSample as Imu
    from test_intersection_quiz import MPS_PER_UNIT, make_quiz_system
    from test_location import junction_scene
    from tools.lane_sim import Plant
    sys_ = make_quiz_system(FixedVoter(sign))
    sys_.imu = object()                                       # an IMU is fitted
    sys_.commands.put(mode)
    sys_.commands.put(UiCommand.START)
    dt = 1.0 / config.CONTROL_HZ
    plant, x, y, yaw, rate, states, phases, poses = Plant(config, dt), start_x, 0.0, 0.0, 0.0, [], [], []
    reacquire_t = None
    for i in range(int(seconds * config.CONTROL_HZ)):
        t = 1.0 + i * dt
        phase = sys_.behaviour.turn_phase
        bias = (pivot1_err_deg if phase == "pivot1" else 0.0) + (turn_err_deg if phase else 0.0)
        sys_.imu_slot.set(Imu(yaw + bias, rate, True, 3, 0.0, t))
        frame = Frame(junction_scene(x - short_m, lateral=-y, yaw_deg=-yaw), t, i + 1, "front")
        sys_.front_slot.set(process_front_frame(frame, False, config))
        main.control_step(sys_, t)
        state, phase = sys_.behaviour.state, sys_.behaviour.turn_phase
        if not states or states[-1] != state:
            states.append(state)
        if phase and (not phases or phases[-1] != phase):
            phases.append(phase)
        speed = sys_.last_drive.speed
        rate = plant.step(sys_.saber.sent[-1], speed)
        yaw += rate * dt
        v = speed * MPS_PER_UNIT * (diagonal_factor if phase == "diagonal" else 1.0)
        x += v * math.cos(math.radians(yaw)) * dt
        y += v * math.sin(math.radians(yaw)) * dt
        poses.append((x, y, yaw))
        if state in (State.SAFE_STOP, State.IDLE) and len(states) > 2:
            break
        if State.REACQUIRE in states:
            reacquire_t = reacquire_t if reacquire_t is not None else t
            if t - reacquire_t >= drive_on_s:
                break
    return states, phases, poses, sys_


# ---------------------------------------------------------------- assist (a), turn step 5

def lined_up(now, heading_deg=2.0, conf=0.9):
    return LaneEstimate(0.0, math.radians(heading_deg), conf, now)


def right_turn_to_pivot(drive):
    start_turn(drive, SignType.RIGHT)
    turn_step(drive, 2.0, config.TURN_PIVOT_S_M + 0.005, ROAD.yaw_deg)
    assert drive.turn_phase == "pivot"
    return 2.0, drive.yaw_target_deg


def assist_loops(drive, t, yaw, loops, **lane_kw):
    # Loops on the last pivot at a steady yaw (still turning, outside
    # TURN_TOL_DEG, so the baseline can't finish) with the front lane given.
    state = None
    for _ in range(loops):
        t += 0.03
        state = turn_step(drive, t, 0.0, yaw, lane_e=lined_up(t, **lane_kw))
    return state, t


def test_assist_off_the_lane_never_ends_a_pivot(drive):
    t, target = right_turn_to_pivot(drive)
    state, _ = assist_loops(drive, t, target + 8.0, config.TURN_SETTLE_FRAMES + 3)
    assert state == State.TURN and drive.turn_phase == "pivot"


def test_assist_ends_the_last_pivot_on_the_new_line(drive, monkeypatch, capsys):
    monkeypatch.setattr(config, "TURN_FRONT_ASSIST_ENABLED", True)
    t, target = right_turn_to_pivot(drive)
    state, t = assist_loops(drive, t, target + config.TURN_HANDOFF_DEG + 2, config.TURN_SETTLE_FRAMES + 2)
    assert state == State.TURN                                 # not nearly done yet
    state, t = assist_loops(drive, t, target + 8.0, config.TURN_SETTLE_FRAMES - 1)
    assert state == State.TURN
    state, t = assist_loops(drive, t, target + 8.0, 1, conf=config.TURN_HANDOFF_CONF - 0.1)
    assert state == State.TURN                                 # a weak frame starts the count again
    state, t = assist_loops(drive, t, target + 8.0, config.TURN_SETTLE_FRAMES)
    assert state == State.REACQUIRE and drive.turn_finished == -1
    assert "pivot ended by the front camera" in capsys.readouterr().out


def test_assist_needs_the_line_lined_up(drive, monkeypatch):
    monkeypatch.setattr(config, "TURN_FRONT_ASSIST_ENABLED", True)
    t, target = right_turn_to_pivot(drive)
    state, _ = assist_loops(drive, t, target + 8.0, config.TURN_SETTLE_FRAMES + 2,
                            heading_deg=config.TURN_HANDOFF_DEG + 5)
    assert state == State.TURN


def test_assist_leaves_the_first_left_pivot_alone(drive, monkeypatch):
    monkeypatch.setattr(config, "TURN_FRONT_ASSIST_ENABLED", True)
    t = left_turn_to(drive, "pivot1")
    state, _ = assist_loops(drive, t, drive.turn_heading_deg - 8.0, config.TURN_SETTLE_FRAMES + 2)
    assert state == State.TURN and drive.turn_phase == "pivot1"


@pytest.mark.parametrize("sign,direction", [(SignType.LEFT, 1), (SignType.RIGHT, -1)])
def test_assist_turns_onto_the_new_road_sooner(sign, direction, monkeypatch):
    # Closed loop: with the assist the last pivot ends on the camera's view of
    # the new line, before the baseline would settle, and REACQUIRE hands
    # over to lane following; the robot then drives on without turning again.
    # The baseline (no assist) is checked the same way: the handoff comes near
    # s = 0, still in the same pass (TURN / EXITING zones), and DRIVE must not
    # APPROACH and DECIDE that junction a second time.
    base_states, _, base_poses, _ = run_turn(sign, drive_on_s=2.0)
    assert math.hypot(*base_poses[-1][:2]) > 0.3              # it drove away along the new road
    monkeypatch.setattr(config, "TURN_FRONT_ASSIST_ENABLED", True)
    states, _, poses, sys_ = run_turn(sign, drive_on_s=2.0)
    assert states == base_states == [State.LANE_FOLLOW, State.APPROACH, State.TURN, State.REACQUIRE,
                                     State.LANE_FOLLOW]
    assert len(poses) < len(base_poses)                       # REACQUIRE began earlier (runs end drive_on_s after it)
    x, y, yaw = poses[-1]
    # Where the baseline is after the same 2 s of lane following (both drift
    # out to about 7 cm over 3 s on the sim's new road; the handoff itself is
    # checked against 5 cm in test_drive_run_turns_onto_the_new_road).
    assert abs(x - base_poses[-1][0]) < 0.02
    assert abs(yaw - direction * config.TURN_ANGLE_DEG) < config.TURN_HANDOFF_DEG
    assert math.hypot(x, y) > 0.3


def rate_at_end(poses):
    # deg/s over the last two poses
    return (poses[-1][2] - poses[-2][2]) * config.CONTROL_HZ


@pytest.mark.parametrize("sign,direction", [(SignType.LEFT, 1), (SignType.RIGHT, -1)])
def test_drive_run_turns_onto_the_new_road(sign, direction, capsys):
    # Each turn with the estimate's error its own values were measured with.
    states, phases, poses, sys_ = run_turn(sign, short_m=LEFT_PIVOT1_SHORT_M if direction > 0 else ESTIMATE_SHORT_M)
    assert states == [State.LANE_FOLLOW, State.APPROACH, State.TURN, State.REACQUIRE]
    assert phases == (["advance", "pivot1", "diagonal", "pivot"] if direction > 0 else ["advance", "pivot"])
    x, y, yaw = poses[-1]
    road = sys_.road_yaw.get()
    # TURN_TOL_DEG + 1: the fitted pivot model overstates the overshoot by about
    # 1 deg (3.5 against 1.7-2.6 on the mat, decision 026); its right pivot
    # settles drifting outward and ends 3.1 deg past. On the mat: 2.0-2.6 deg, held.
    assert yaw - direction * config.TURN_ANGLE_DEG == pytest.approx(road.yaw_deg - direction * config.TURN_ANGLE_DEG, abs=config.TURN_TOL_DEG + 1)
    assert abs(rate_at_end(poses)) < config.TURN_SETTLE_MAX_DPS * 2      # slowed, not swinging through
    # On the new road's centre line, within the 5 cm offset lane following is checked
    # against (the left turn ends about 0.3 cm short here: pivot 1 22 cm out with the
    # diagonal sized for 20, decision 040, less pivot 1 on the frame after s passes
    # its point and the learned speed 2% low from the dashes' undercount).
    assert abs(x) < 0.05
    out = capsys.readouterr().out
    assert f"DECIDE: {sign.name}" in out
    if direction > 0:
        assert "(learned)" in out                             # the advance taught the speed


# ---------------------------------------------------------------- assist (b) (turn step 8, decision 035)

def side_line(x, seq, t):
    # A side frame with the cross road's line x m ahead of the rear axle (None: not seen).
    import numpy as np
    from robot_types import SideResult
    return SideResult(np.zeros((2, 2, 3), np.uint8), 100.0, t, seq, axle_line_x_m=x)


def advance_frames(drive, t, frames, s):
    # One loop per (x, seq) side frame at s; returns the time after them.
    for x, seq in frames:
        t += 0.03
        turn_step(drive, t, s, ROAD.yaw_deg, side=side_line(x, seq, t) if seq is not None else None)
    return t


@pytest.fixture
def side_assist(monkeypatch):
    # The readings below are written for a lead of 0: the measured lead
    # only moves the point (test_side_assist_lead_moves_the_point).
    monkeypatch.setattr(config, "TURN_SIDE_ASSIST_ENABLED", True)
    monkeypatch.setattr(config, "SIDE_AXLE_LINE_TOL_M", 0.0)


def test_side_assist_off_the_line_never_ends_the_advance(drive, monkeypatch):
    monkeypatch.setattr(config, "TURN_SIDE_ASSIST_ENABLED", False)
    t = start_turn(drive, SignType.RIGHT)
    advance_frames(drive, t, [(-0.01, 1), (-0.01, 2), (-0.01, 3)], config.TURN_PIVOT_S_M - 0.02)
    assert drive.turn_phase == "advance"                     # the baseline: s decides


def test_side_assist_pivots_on_the_line(drive, side_assist, capsys):
    t = start_turn(drive, SignType.RIGHT)
    s = config.TURN_PIVOT_S_M - 0.01                          # short of s's own point
    t = advance_frames(drive, t, [(0.05, 1), (0.0, 2), (0.0, 2)], s)
    assert drive.turn_phase == "advance"                      # one new frame at the point; a repeat doesn't count
    advance_frames(drive, t, [(-0.004, 3)], s)
    assert (drive.turn_phase, drive.turn_heading_deg) == ("pivot", drive.yaw_target_deg)
    assert "TURN: pivot at s -0.09 (line -0.4 cm)" in capsys.readouterr().out


def test_side_assist_waits_for_the_line_past_s(drive, side_assist):
    # The line seen short of its point: s's own point no longer ends the advance.
    t = start_turn(drive, SignType.RIGHT)
    advance_frames(drive, t, [(0.04, 1), (0.03, 2)], config.TURN_PIVOT_S_M + 0.01)
    assert drive.turn_phase == "advance"


def test_side_assist_ignores_a_line_far_from_s(drive, side_assist, capsys):
    # A reading further than SIDE_FIX_GATE_M from where s puts the line is
    # not the cross road's: never seen, so s decides.
    t = start_turn(drive, SignType.RIGHT)
    s = -0.30
    t = advance_frames(drive, t, [(0.0, 1), (0.0, 2), (0.0, 3)], s)
    assert drive.turn_phase == "advance"
    advance_frames(drive, t, [(None, 4)], config.TURN_PIVOT_S_M + 0.005)
    assert drive.turn_phase == "pivot"
    assert "(s, no line)" in capsys.readouterr().out


def test_side_assist_without_a_side_camera_falls_back_to_s(drive, side_assist):
    t = start_turn(drive, SignType.RIGHT)
    advance_frames(drive, t, [(None, None)], config.TURN_PIVOT_S_M + 0.005)
    assert drive.turn_phase == "pivot"


def test_side_assist_ignores_a_stale_side_frame(drive, side_assist):
    t = start_turn(drive, SignType.RIGHT)
    s = config.TURN_PIVOT_S_M - 0.02
    for seq in (1, 2, 3):
        t += 0.03
        turn_step(drive, t, s, ROAD.yaw_deg, side=side_line(0.0, seq, t - config.MAX_OBS_AGE_S - 0.01))
    assert drive.turn_phase == "advance"


def test_side_assist_line_lost_ends_late_on_s(drive, side_assist, capsys):
    t = start_turn(drive, SignType.RIGHT)
    t = advance_frames(drive, t, [(0.10, 1)], -0.10)          # seen, short of the point
    t = advance_frames(drive, t, [(None, 2)], config.TURN_PIVOT_S_M + 0.02)
    assert drive.turn_phase == "advance"                      # s's own point no longer ends it
    late = config.TURN_PIVOT_S_M + config.SIDE_ASSIST_S_LATE_M
    t = advance_frames(drive, t, [(None, 2)], late)           # a repeat of the missing frame: not a new miss
    assert drive.turn_phase == "advance"
    advance_frames(drive, t, [(None, 3)], late)               # SIDE_AXLE_LINE_FRAMES misses: lost
    assert drive.turn_phase == "pivot"
    assert "(s, line lost)" in capsys.readouterr().out


def test_side_assist_line_still_read_short_keeps_driving_past_the_late_point(drive, side_assist):
    # Run 20261209_181751: the line still read +4.9 cm when s passed the
    # late point; only a lost line hands back to s.
    t = start_turn(drive, SignType.RIGHT)
    late = config.TURN_PIVOT_S_M + config.SIDE_ASSIST_S_LATE_M
    t = advance_frames(drive, t, [(0.065, 1), (0.049, 2)], late + 0.005)
    assert drive.turn_phase == "advance"
    advance_frames(drive, t, [(-0.001, 3), (-0.003, 4)], late + 0.03)
    assert drive.turn_phase == "pivot"


def test_side_assist_stale_side_after_the_line_is_lost(drive, side_assist):
    t = start_turn(drive, SignType.RIGHT)
    t = advance_frames(drive, t, [(0.10, 1)], -0.10)
    t += 0.03
    late = config.TURN_PIVOT_S_M + config.SIDE_ASSIST_S_LATE_M
    turn_step(drive, t, late, ROAD.yaw_deg, side=side_line(0.0, 2, t - config.MAX_OBS_AGE_S - 0.01))
    assert drive.turn_phase == "pivot"


def test_side_assist_starts_the_left_turns_first_pivot_on_the_line(drive, side_assist, capsys):
    # Decision 039: pivot 1 on the side line at TURN_LEFT_PIVOT1_LINE_M +
    # SIDE_LEFT_LINE_LEAD_M, whatever s says (here still short of its point).
    t = start_turn(drive, SignType.LEFT)
    point = config.TURN_LEFT_PIVOT1_LINE_M + config.SIDE_LEFT_LINE_LEAD_M
    s = -point - 0.01                                         # where s puts the line: 1 cm off the reading
    t = advance_frames(drive, t, [(point + 0.02, 1), (point - 0.005, 2)], s)
    assert drive.turn_phase == "advance"                      # one frame at the point
    advance_frames(drive, t, [(point - 0.012, 3)], s)
    assert drive.turn_phase == "pivot1"
    assert f"(line {(point - 0.012) * 100:+.1f} cm)" in capsys.readouterr().out


def test_side_assist_left_without_a_line_pivots_on_s(drive, side_assist, capsys):
    t = start_turn(drive, SignType.LEFT)
    advance_frames(drive, t, [(None, 1), (None, 2)], config.TURN_LEFT_PIVOT1_S_M + 0.005)
    assert drive.turn_phase == "pivot1"
    assert "(s, no line)" in capsys.readouterr().out


def test_side_assist_lead_moves_the_point(drive, side_assist, monkeypatch):
    monkeypatch.setattr(config, "SIDE_AXLE_LINE_TOL_M", 0.08)
    t = start_turn(drive, SignType.RIGHT)
    s = config.TURN_PIVOT_S_M - 0.02
    t = advance_frames(drive, t, [(0.10, 1), (0.079, 2)], s)
    assert drive.turn_phase == "advance"                      # one frame inside the lead
    advance_frames(drive, t, [(0.065, 3)], s)
    assert drive.turn_phase == "pivot"

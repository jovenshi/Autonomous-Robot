"""SEARCH (decisions 049, 059): a lane lost in LANE_FOLLOW or REACQUIRE, with
a fresh, valid IMU and road_yaw anchored this run, first holds road_yaw for
SEARCH_HOLD_M (or SEARCH_HOLD_MAX_S), then pivots to face it and waits;
LANE_FOLLOW once the lane is back, SAFE_STOP "lane lost" after
LANE_SEARCH_TIMEOUT_S of the stopped search. A junction pass or the end mat
during the hold is handled as in LANE_FOLLOW. The override (decision 059)
takes the cap and the stopped search away. Scripted Behaviour steps, then
closed loops through main's control_step on rendered straight-road frames
with the robot model (tools/lane_sim Plant). No robot needed."""
import math
import os
import sys
import threading

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
import main  # noqa: E402
from behavior.state_machine import Behaviour  # noqa: E402
from control.command import drive_for_state  # noqa: E402
from control.lane_controller import LaneController  # noqa: E402
from control.mixer import mix  # noqa: E402
from control.turn_controller import hold_steer, turn_steer  # noqa: E402
from perception.pipeline import process_front_frame  # noqa: E402
from robot_types import (DriveCmd, Frame, ImuSample, LaneEstimate, LocationObs, RoadYaw, RunMode,  # noqa: E402
                         State, UiCommand, Zone)
from test_end_of_course import front as end_front  # noqa: E402
from test_intersection_quiz import loc, make_quiz_system, mid  # noqa: E402
from test_location import junction_scene  # noqa: E402
from tools.lane_sim import Plant  # noqa: E402

ROAD = RoadYaw(yaw_deg=0.0, t_anchor=0.0, valid=True)
UNANCHORED = RoadYaw(yaw_deg=0.0, t_anchor=0.0, valid=False)
DT = 1.0 / config.CONTROL_HZ
# The hold's length with no learned speed: SEARCH_HOLD_M at APPROACH_SPEED on
# TURN_SPEED_FALLBACK_MPS_PER_UNIT (2.14 s), under SEARCH_HOLD_MAX_S.
FALLBACK_HOLD_S = config.SEARCH_HOLD_M / (config.TURN_SPEED_FALLBACK_MPS_PER_UNIT * config.APPROACH_SPEED)


def seen(t, conf=0.9):
    return LaneEstimate(0.0, 0.0, conf, t)


def lost(t):
    return LaneEstimate(None, None, 0.0, t)


def heading(yaw, t, rate=0.0, valid=True):
    return ImuSample(yaw, rate, valid, 3, 0.0, t)


def no_pass(speed=None):
    # No junction pass under way, with a learned speed (m/s per unit) or none.
    return LocationObs(Zone.CONTINUE, False, False, None, 0.0, "none", 0.0, speed_mps_per_unit=speed)


def step(beh, t, lane, yaw=0.0, road=ROAD, rate=0.0, imu_t=None, commands=(), location=None, front=None):
    imu = heading(yaw, t if imu_t is None else imu_t, rate)
    return beh.step(front, None, lane, road, None, imu, list(commands), False, t, location)


@pytest.fixture
def beh():
    b = Behaviour(config)
    step(b, 0.0, seen(0.0), commands=[UiCommand.START])
    assert step(b, 0.03, seen(0.03)) == State.LANE_FOLLOW
    return b


def lose_lane(beh, yaw=0.0, road=ROAD, t0=0.03, location=None):
    # Steps with no lane until just past LANE_LOST_TIMEOUT_S; returns the time.
    t = t0 + DT
    while t <= t0 + config.LANE_LOST_TIMEOUT_S + DT:
        step(beh, t, lost(t), yaw, road, location=location)
        t += DT
    return t - DT


def hold_until_it_ends(beh, t, yaw=0.0, location=None, limit_s=10.0):
    # Steps with no lane while SEARCH holds road_yaw; returns the time the
    # hold ended (None if it did not within limit_s).
    end = t + limit_s
    while t < end:
        t += DT
        step(beh, t, lost(t), yaw, location=location)
        if beh.search_phase != "hold":
            return t
    return None


# ---------------------------------------------------------------- scripted: entry and the hold

@pytest.mark.parametrize("from_state", [State.LANE_FOLLOW, State.REACQUIRE])
def test_lane_lost_with_road_yaw_holds_heading(beh, from_state, capsys):
    beh._enter(from_state, 0.03)
    lose_lane(beh, yaw=-12.0)
    assert beh.state == State.SEARCH and beh.search_phase == "hold" and beh.stop_reason is None
    out = capsys.readouterr().out
    assert "SEARCH: lane lost, the road +12.0 deg away; holding road_yaw for 0.50 m" in out
    assert "fallback" in out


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


def test_hold_ends_at_the_distance_cap(beh, capsys):
    # A learned 0.96 m/s per unit: 0.50 m at 0.3 is 1.74 s, under SEARCH_HOLD_MAX_S.
    fast = no_pass(0.96)
    t = lose_lane(beh, location=fast)
    entered = beh.state_t
    ended = hold_until_it_ends(beh, t, yaw=-3.0, location=fast)
    hold_s = config.SEARCH_HOLD_M / (0.96 * config.APPROACH_SPEED)
    assert hold_s < config.SEARCH_HOLD_MAX_S
    assert ended - entered == pytest.approx(hold_s, abs=1.5 * DT)
    assert beh.state == State.SEARCH and beh.search_phase == "pivot"
    out = capsys.readouterr().out
    assert "m (distance cap); pivoting +3.0 deg to face the road" in out


def test_hold_ends_at_the_time_cap(beh, capsys):
    # A learned 0.5 m/s per unit: 0.50 m would take 3.3 s; SEARCH_HOLD_MAX_S ends it.
    slow = no_pass(0.5)
    t = lose_lane(beh, location=slow)
    entered = beh.state_t
    ended = hold_until_it_ends(beh, t, location=slow)
    assert ended - entered == pytest.approx(config.SEARCH_HOLD_MAX_S, abs=1.5 * DT)
    assert beh.search_phase == "pivot"
    out = capsys.readouterr().out
    assert f"hold ended after {config.SEARCH_HOLD_MAX_S:.1f} s" in out and "(time cap)" in out


def test_judging_pauses_do_not_count_against_the_hold(beh):
    t = lose_lane(beh)
    entered = beh.state_t
    beh._pause_until = t + 1.0                                 # a judging pause (Drive with Pauses, the quiz)
    ended = hold_until_it_ends(beh, t)
    assert ended - entered == pytest.approx(FALLBACK_HOLD_S + 1.0, abs=2 * DT)


def test_lane_back_during_the_hold_returns_to_lane_follow(beh, capsys):
    t = lose_lane(beh)
    for i in range(config.REACQUIRE_FRAMES - 1):
        t += DT
        assert step(beh, t, seen(t)) == State.SEARCH
    t += DT
    step(beh, t, lost(t))                                      # one miss restarts the count
    for i in range(config.REACQUIRE_FRAMES - 1):
        t += DT
        assert step(beh, t, seen(t)) == State.SEARCH and beh.search_phase == "hold"
    t += DT
    assert step(beh, t, seen(t)) == State.LANE_FOLLOW
    assert "SEARCH: lane found after" in capsys.readouterr().out


def test_weak_lane_does_not_end_the_search(beh):
    t = lose_lane(beh)
    for i in range(3 * config.REACQUIRE_FRAMES):
        t += DT
        assert step(beh, t, seen(t, conf=config.REACQUIRE_CONF - 0.05)) == State.SEARCH


def test_stale_imu_during_the_hold_stops(beh):
    t = lose_lane(beh)
    assert beh.search_phase == "hold"
    assert step(beh, t + 0.5, lost(t + 0.5), imu_t=t) == State.SAFE_STOP
    assert beh.stop_reason == "IMU data stale"


# ---------------------------------------------------------------- scripted: the stopped search after the hold

def test_pivot_ends_when_turn_done(beh):
    t = hold_until_it_ends(beh, lose_lane(beh, yaw=-12.0), yaw=-12.0)
    for _ in range(config.TURN_SETTLE_FRAMES + 2):            # still swinging: not done
        t += DT
        step(beh, t, lost(t), yaw=-0.5, rate=config.TURN_SETTLE_MAX_DPS + 5.0)
    assert beh.search_phase == "pivot"
    for _ in range(config.TURN_SETTLE_FRAMES):
        t += DT
        step(beh, t, lost(t), yaw=-0.5)
    assert beh.state == State.SEARCH and beh.search_phase == "wait"


def test_lane_back_in_the_stopped_search_returns_to_lane_follow(beh):
    t = hold_until_it_ends(beh, lose_lane(beh))
    for i in range(config.REACQUIRE_FRAMES):
        t += DT
        state = step(beh, t, seen(t))
    assert state == State.LANE_FOLLOW


def test_lane_never_back_stops_after_the_hold_and_the_limit(beh):
    t = lose_lane(beh)
    ended = hold_until_it_ends(beh, t)
    assert ended - beh.state_t == pytest.approx(FALLBACK_HOLD_S, abs=1.5 * DT)
    t = ended
    while t < ended + config.LANE_SEARCH_TIMEOUT_S - DT:
        t += DT
        assert step(beh, t, lost(t)) == State.SEARCH
    t = ended + config.LANE_SEARCH_TIMEOUT_S + 0.05
    assert step(beh, t, lost(t)) == State.SAFE_STOP
    assert beh.stop_reason == "lane lost"


def test_stale_imu_in_the_stopped_search_stops(beh):
    t = hold_until_it_ends(beh, lose_lane(beh))
    assert step(beh, t + 0.5, lost(t + 0.5), imu_t=t) == State.SAFE_STOP
    assert beh.stop_reason == "IMU data stale"


@pytest.mark.parametrize("mode", [UiCommand.MODE_LANE, UiCommand.MODE_DRIVE_PAUSED,
                                  UiCommand.MODE_INTERSECTION])
def test_every_driving_mode_holds_the_same(mode):
    # Decision 059: the hold is SEARCH's, with no mode check.
    b = Behaviour(config)
    step(b, 0.0, seen(0.0), commands=[mode, UiCommand.START])
    step(b, 0.03, seen(0.03))
    t = lose_lane(b)
    assert b.state == State.SEARCH and b.search_phase == "hold"
    assert hold_until_it_ends(b, t) - b.state_t == pytest.approx(FALLBACK_HOLD_S, abs=1.5 * DT)


# ---------------------------------------------------------------- scripted: junctions, signs and the end mat

def test_a_pass_reached_during_the_hold_goes_to_approach(beh, capsys):
    # The hold carried the robot into READ_SIGN: APPROACH, which holds
    # road_yaw on the lost lane (decision 037) and DECIDEs at the pause point.
    t = lose_lane(beh, location=loc(None))
    t += DT
    assert step(beh, t, lost(t), location=loc(mid(1))) == State.APPROACH
    assert "SEARCH: a junction pass while holding road_yaw -> APPROACH" in capsys.readouterr().out
    t += DT
    assert step(beh, t, lost(t), location=loc(mid(1))) == State.APPROACH and beh.approach_hold
    t += DT
    assert step(beh, t, lost(t), location=loc(mid(2))) == State.TURN      # DECIDE: no sign, DEFAULT_ACTION


def test_a_decided_pass_is_not_approached_again(beh):
    # After a turn the pass is decided: the hold carries on through it.
    beh._pass_decided = True
    t = lose_lane(beh, location=loc(mid(4)))
    t += DT
    assert step(beh, t, lost(t), location=loc(mid(5))) == State.SEARCH and beh.search_phase == "hold"


def test_no_pass_check_in_the_stopped_search(beh):
    t = hold_until_it_ends(beh, lose_lane(beh, location=loc(None)), location=loc(None))
    t += DT
    assert step(beh, t, lost(t), location=loc(mid(1))) == State.SEARCH


def test_signs_are_read_during_the_hold_only():
    flag = threading.Event()
    b = Behaviour(config, signs_enabled=flag)
    step(b, 0.0, seen(0.0), commands=[UiCommand.START], location=loc(None))
    step(b, 0.03, seen(0.03), location=loc(None))
    assert flag.is_set()                                       # LANE_FOLLOW between passes
    t = lose_lane(b, location=loc(None))
    assert b.search_phase == "hold" and flag.is_set()
    hold_until_it_ends(b, t, location=loc(None))
    assert not flag.is_set()


def test_end_mat_seen_during_the_hold_finishes(beh):
    t = lose_lane(beh)
    for seq in range(1, config.END_FRONT_FRAMES + 1):
        t += DT
        step(beh, t, lost(t), front=end_front(seq, t))
    assert beh.state == State.FINISHED and beh.finish_phase == "onto_mat"


def test_end_mat_is_not_looked_for_in_the_stopped_search(beh):
    t = hold_until_it_ends(beh, lose_lane(beh))
    for seq in range(1, config.END_FRONT_FRAMES + 3):
        t += DT
        step(beh, t, lost(t), front=end_front(seq, t))
    assert beh.state == State.SEARCH


# ---------------------------------------------------------------- scripted: the override

def test_override_toggles_in_any_state_and_is_kept_across_runs(capsys):
    b = Behaviour(config)
    assert not b.override
    step(b, 0.0, seen(0.0), commands=[UiCommand.OVERRIDE])
    assert b.override and b.state == State.IDLE
    step(b, 0.03, seen(0.03), commands=[UiCommand.START])
    step(b, 0.06, seen(0.06), commands=[UiCommand.STOP])
    assert b.override
    step(b, 0.09, seen(0.09), commands=[UiCommand.OVERRIDE])
    assert not b.override
    out = capsys.readouterr().out
    assert "Override on" in out and "Override off" in out


def test_override_holds_with_no_cap_and_never_stops_lane_lost(beh):
    step(beh, 0.03, seen(0.03), commands=[UiCommand.OVERRIDE])
    t = lose_lane(beh)
    assert hold_until_it_ends(beh, t, limit_s=FALLBACK_HOLD_S + config.LANE_SEARCH_TIMEOUT_S + 3.0) is None
    assert beh.state == State.SEARCH and beh.search_phase == "hold"


def test_override_on_in_the_stopped_search_holds_again(beh, capsys):
    t = hold_until_it_ends(beh, lose_lane(beh))
    t += DT
    step(beh, t, lost(t), commands=[UiCommand.OVERRIDE])
    assert beh.search_phase == "hold"
    assert "SEARCH: override on; holding road_yaw again" in capsys.readouterr().out


def test_override_off_past_the_cap_ends_the_hold_then_stops_after_the_limit(beh):
    step(beh, 0.03, seen(0.03), commands=[UiCommand.OVERRIDE])
    t = lose_lane(beh)
    for _ in range(int(4.0 / DT)):                             # well past the cap
        t += DT
        step(beh, t, lost(t))
    t += DT
    step(beh, t, lost(t), commands=[UiCommand.OVERRIDE])
    assert beh.search_phase == "pivot"
    off_t = t
    while t < off_t + config.LANE_SEARCH_TIMEOUT_S - DT:
        t += DT
        assert step(beh, t, lost(t)) == State.SEARCH
    t = off_t + config.LANE_SEARCH_TIMEOUT_S + 0.05
    assert step(beh, t, lost(t)) == State.SAFE_STOP and beh.stop_reason == "lane lost"


def test_override_cannot_hold_without_an_imu_and_road_yaw(beh):
    step(beh, 0.03, seen(0.03), commands=[UiCommand.OVERRIDE])
    t = 0.03 + config.LANE_LOST_TIMEOUT_S + 0.05
    assert step(beh, t, lost(t), road=UNANCHORED) == State.SAFE_STOP
    assert beh.stop_reason == "lane lost"


# ---------------------------------------------------------------- drive_for_state

def test_drive_holds_road_yaw_then_pivots_then_stands_still(beh):
    # One motion selector (decision 012): Behaviour sets search_phase,
    # drive_for_state carries it out.
    ctrl = LaneController(config)
    t = lose_lane(beh, yaw=-12.0)
    imu = heading(-12.0, t, rate=20.0)
    assert beh.search_phase == "hold"
    assert drive_for_state(State.SEARCH, lost(t), imu, beh, ctrl, None, config, ROAD) \
        == DriveCmd(config.APPROACH_SPEED, hold_steer(-12.0, 0.0, config))
    beh.search_phase = "pivot"
    cmd = drive_for_state(State.SEARCH, lost(t), imu, beh, ctrl, None, config, ROAD)
    assert cmd == DriveCmd(config.TURN_SPEED, turn_steer(-12.0, 0.0, 20.0, config)) and cmd.steer > 0
    beh.search_phase = "wait"
    assert drive_for_state(State.SEARCH, lost(t), imu, beh, ctrl, None, config, ROAD) == DriveCmd(0.0, 0.0)
    for phase in ("hold", "pivot"):
        beh.search_phase = phase
        assert drive_for_state(State.SEARCH, lost(t), imu, beh, ctrl, None, config, UNANCHORED) \
            == DriveCmd(0.0, 0.0)


# ---------------------------------------------------------------- closed loop

def run_straight(seconds, knock_deg=0.0, knock_t=None, dark=(), shove_m=0.0, mode=UiCommand.MODE_DRIVE,
                 ui_q=None, trace=None):
    # The robot lane-following a straight road (no junction) from s = -3 m:
    # every loop the front camera sees the road from the robot's real pose,
    # and the robot model (tools/lane_sim Plant) moves it by the wheel
    # commands. knock_deg (+ = left) is added to its heading at knock_t, and
    # shove_m (+ = right) to its lateral offset; in
    # each (start, end) of dark no new front frame arrives (the lane drops
    # out). mode: the run mode's UiCommand; ui_q: a queue standing in for
    # the display's, to collect the UiPackets; trace: a list to append
    # (t, state, speed, true s) to every loop. Returns (states seen, the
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
        if trace is not None:
            trace.append((t, sys_.behaviour.state, drive.speed, s_true))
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


def searched_m(trace):
    # Metres the robot moved (true s) while in SEARCH.
    s = [s_true for _, state, _, s_true in trace if state == State.SEARCH]
    return s[-1] - s[0] if s else 0.0


@pytest.mark.parametrize("mode", [UiCommand.MODE_DRIVE, UiCommand.MODE_LANE])
@pytest.mark.parametrize("dark", [(2.0, 3.0), (2.0, 3.5)])
def test_closed_loop_dropout_carries_on_and_picks_the_line_back_up(mode, dark):
    # Decision 059: the lane blanked; SEARCH drives on, holding road_yaw,
    # and lane following takes back over when the frames come back.
    trace = []
    states, sys_, plant = run_straight(dark[1] + 2.0, dark=[dark], mode=mode, trace=trace)
    assert states == [State.LANE_FOLLOW, State.SEARCH, State.LANE_FOLLOW]
    assert all(speed == config.APPROACH_SPEED for _, state, speed, _ in trace if state == State.SEARCH)
    assert 0.0 < searched_m(trace) < config.SEARCH_HOLD_M
    assert abs(plant.lateral) < 0.05 and abs(math.degrees(plant.heading)) < 5.0


def test_closed_loop_lane_never_back_stops_after_the_hold_and_the_limit():
    trace = []
    states, sys_, plant = run_straight(2.0 + config.LANE_LOST_TIMEOUT_S + config.SEARCH_HOLD_MAX_S
                                       + config.LANE_SEARCH_TIMEOUT_S + 1.0, dark=[(2.0, 99.0)], trace=trace)
    assert states == [State.LANE_FOLLOW, State.SEARCH, State.SAFE_STOP]
    assert sys_.behaviour.stop_reason == "lane lost"
    assert searched_m(trace) == pytest.approx(config.SEARCH_HOLD_M, abs=0.05)   # the learned speed is the plant's
    held = [t for t, state, speed, _ in trace if state == State.SEARCH and speed > 0]
    hold_s = held[-1] - held[0] + DT
    assert hold_s < config.SEARCH_HOLD_MAX_S                                   # the distance cap ended it
    lost_s = sys_.behaviour.state_t - 2.0
    assert lost_s == pytest.approx(config.LANE_LOST_TIMEOUT_S + hold_s + config.LANE_SEARCH_TIMEOUT_S, abs=0.3)

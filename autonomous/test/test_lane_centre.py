"""Lane Centering, Station 3's mode (decision 051): DRIVE's path with no signs
read and every junction straight on (DECIDE always CROSS), no judging pause,
each zone and what the robot does spoken. APPROACH's hold, SEARCH, the
recovery pivot and FINISHED as in DRIVE. Scripted, then closed loop through
main's control_step on synthetic junction frames. No robot needed."""
import math
import os
import queue
import sys
import threading

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from behavior.state_machine import Behaviour  # noqa: E402
from robot_types import RunMode, SignType, State, UiCommand  # noqa: E402
from test_drive_junction import FixedVoter, approach_step, drive_step, to_pause_zone  # noqa: E402
from test_end_of_course import Run, side_reads_the_mat  # noqa: E402
from test_intersection_quiz import mid, run_quiz, strips_shown, whole_pass_strips  # noqa: E402
from test_lane_search import run_straight  # noqa: E402


@pytest.fixture
def signs_on():
    return threading.Event()


@pytest.fixture
def lane_centre(signs_on):
    beh = Behaviour(config, signs_on, threading.Event(), threading.Event())
    drive_step(beh, 0.0, commands=[UiCommand.MODE_LANE, UiCommand.START])
    assert beh.mode == RunMode.LANE_CENTRE
    assert drive_step(beh, 0.03) == State.LANE_FOLLOW
    return beh


# ---------------------------------------------------------------- scripted

@pytest.mark.parametrize("sign", [None, SignType.NONE, SignType.LEFT, SignType.RIGHT, SignType.PAUSE])
def test_every_junction_crosses_whatever_the_sign(lane_centre, sign):
    # No sign (DRIVE would turn right, DEFAULT_ACTION) or a stray vote:
    # straight on, never a turn or a pause.
    assert to_pause_zone(lane_centre, sign) == State.CROSS


def test_signs_are_never_read(lane_centre, signs_on):
    for t, s in ((1.0, None), (1.03, mid(1)), (1.06, mid(2)), (1.09, mid(5))):
        drive_step(lane_centre, t, s)
        assert not signs_on.is_set()


def test_a_weak_lane_on_the_approach_holds_road_yaw(lane_centre):
    # Decision 037, as in DRIVE.
    assert approach_step(lane_centre, 1.0, mid(1)) == State.APPROACH
    approach_step(lane_centre, 1.03, mid(1), lateral=-1.4, heading=1.1, conf=0.28)
    assert lane_centre.approach_hold
    t = 1.03
    while t < 1.03 + 2 * config.LANE_LOST_TIMEOUT_S:
        t += 0.03
        assert approach_step(lane_centre, t, mid(1), lateral=None, heading=None, conf=0.0) == State.APPROACH
    assert approach_step(lane_centre, t + 0.03, mid(2)) == State.CROSS
    assert not lane_centre.approach_hold


def test_end_mat_finishes_and_stops():
    run = Run()
    run.b.mode = RunMode.LANE_CENTRE
    run.to_finished()
    side_reads_the_mat(run)
    while run.b.finish_phase == "onto_mat":
        run.loop()
    assert run.b.state == State.FINISHED and run.b.finish_phase == "stopped"
    assert run.drive().speed == 0.0


# ---------------------------------------------------------------- closed loop

def test_closed_straight_junction_run(capsys, tmp_path):
    # A sign in view is never read (the voter is not asked); CROSS with no
    # judging pause; every zone shown and spoken as in the quiz, and the
    # action phrases too.
    from test_main import drain
    from test_operator import ready
    ui_q, voter = queue.Queue(), FixedVoter(SignType.LEFT)
    zones, states, s_end, paused = run_quiz(-1.6, 40.0, capsys, mode=UiCommand.MODE_LANE,
                                            voter=voter, ui_q=ui_q)
    assert states[:4] == [State.LANE_FOLLOW, State.APPROACH, State.CROSS, State.REACQUIRE]
    assert not {State.TURN, State.STOP_HOLD, State.SAFE_STOP, State.IDLE} & set(states)
    assert paused == 0 and s_end >= config.LOCATION_PASS_END_M and voter.calls == 0
    assert "DECIDE: STRAIGHT" in capsys.readouterr().out
    packets = drain(ui_q)
    assert strips_shown(packets) == whole_pass_strips()             # the banner's strip
    ann, player = ready(tmp_path)
    for p in packets:
        ann.update(p, p.t)
    for t in range(10):
        ann.update(packets[-1], packets[-1].t + 1 + t)
    spoken = [z for z in player.played if z.startswith("zone_")]
    assert spoken[0] == "zone_READ_SIGN" and spoken[-1] == "zone_CONTINUE"
    assert [p for p in player.played if p.startswith("state_")] == \
        ["state_CROSS", "state_LANE_FOLLOW_FROM_REACQUIRE"]
    assert not [p for p in player.played if p.startswith("sign_")]


def test_closed_empty_junction_goes_straight(capsys):
    zones, states, s_end, _ = run_quiz(-1.6, 40.0, capsys, mode=UiCommand.MODE_LANE)
    assert states[:4] == [State.LANE_FOLLOW, State.APPROACH, State.CROSS, State.REACQUIRE]
    assert State.TURN not in states and s_end >= config.LOCATION_PASS_END_M


@pytest.mark.parametrize("knock_deg", [25.0, -25.0])
def test_closed_heading_knock_recovers(knock_deg):
    # The recovery pivot (past RECOVER_DEG), as in DRIVE.
    states, sys_, plant = run_straight(6.0, knock_deg, knock_t=2.0, mode=UiCommand.MODE_LANE)
    assert sys_.behaviour.mode == RunMode.LANE_CENTRE
    assert State.SAFE_STOP not in states and states[-1] == State.LANE_FOLLOW
    assert abs(math.degrees(plant.heading)) < 5.0 and abs(plant.lateral) < 0.05


def test_closed_lost_lane_is_searched():
    # SEARCH (decision 049), as in DRIVE.
    states, sys_, plant = run_straight(10.0, -18.0, knock_t=2.0, shove_m=0.2, mode=UiCommand.MODE_LANE)
    assert states == [State.LANE_FOLLOW, State.SEARCH, State.LANE_FOLLOW]
    assert abs(math.degrees(plant.heading)) < 5.0 and abs(plant.lateral) < 0.05


@pytest.mark.parametrize("shove_m", [0.10, -0.10, 0.15, -0.15])
def test_closed_offset_start_speaks_correcting_then_centred(tmp_path, shove_m):
    # Decision 053: started off the line (+ = right of it), it steers back:
    # one Correcting (the way it steers), then one Centred.
    from test_main import drain
    from test_operator import ready
    ui_q = queue.Queue()
    states, sys_, plant = run_straight(6.0, knock_t=1.0, shove_m=shove_m, mode=UiCommand.MODE_LANE, ui_q=ui_q)
    assert states == [State.LANE_FOLLOW] and abs(plant.lateral) < 0.02
    ann, player = ready(tmp_path)
    packets = drain(ui_q)
    for p in packets:
        ann.update(p, p.t)
    for i in range(10):
        ann.update(None, packets[-1].t + 2.0 * (i + 1))
    steer = "LEFT" if shove_m > 0 else "RIGHT"
    assert player.played == [f"state_CORRECTING_{steer}", "state_CENTRED"]

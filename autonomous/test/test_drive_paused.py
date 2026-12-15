"""Drive with Pauses (decision 057): DRIVE with the intersection quiz's
judging pause of ZONE_PAUSE_S at each zone change, none started in TURN;
every zone spoken, as in the quiz. Scripted, then closed loop through main's
control_step on synthetic junction frames. No robot needed."""
import os
import queue
import sys
import threading

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from behavior.state_machine import Behaviour  # noqa: E402
from robot_types import RunMode, SignType, State, UiCommand  # noqa: E402
from test_drive_junction import (ESTIMATE_SHORT_M, LEFT_PIVOT1_SHORT_M, ROAD, FixedVoter, drive_step,  # noqa: E402
                                 run_turn, turn_step)
from test_intersection_quiz import B, mid, run_quiz, strips_shown, whole_pass_strips  # noqa: E402

PAUSE = config.ZONE_PAUSE_S


@pytest.fixture
def signs_on():
    return threading.Event()


@pytest.fixture
def paused_drive(signs_on):
    beh = Behaviour(config, signs_on, threading.Event(), threading.Event())
    drive_step(beh, 0.0, commands=[UiCommand.MODE_DRIVE_PAUSED, UiCommand.START])
    assert beh.mode == RunMode.DRIVE_PAUSED
    assert drive_step(beh, 0.03) == State.LANE_FOLLOW
    return beh


# ---------------------------------------------------------------- scripted

def test_a_zone_change_pauses_and_signs_are_read(paused_drive, signs_on):
    assert drive_step(paused_drive, 1.0, mid(1), SignType.STRAIGHT) == State.APPROACH
    assert signs_on.is_set()                                  # DRIVE's reading window
    assert drive_step(paused_drive, 1.03, mid(2), SignType.STRAIGHT) == State.CROSS
    assert paused_drive.paused                                # Read -> Pause: stopped for the judge
    drive_step(paused_drive, 1.03 + PAUSE + 0.01, mid(2), SignType.STRAIGHT)
    assert not paused_drive.paused


def test_no_pause_starts_in_a_turn(paused_drive):
    turn_step(paused_drive, 1.0, mid(1), ROAD.yaw_deg, SignType.RIGHT)
    assert turn_step(paused_drive, 1.03, mid(2), ROAD.yaw_deg) == State.TURN   # DECIDE, same step
    t = 1.03 + PAUSE + 0.01
    turn_step(paused_drive, t, mid(2), ROAD.yaw_deg)
    assert not paused_drive.paused                            # the Pause zone's stop is over
    turn_step(paused_drive, t + 0.03, mid(3), ROAD.yaw_deg)   # Entering, in TURN
    assert paused_drive.state == State.TURN and not paused_drive.paused
    turn_step(paused_drive, t + 0.06, mid(4), ROAD.yaw_deg)   # Turn zone, in TURN
    assert not paused_drive.paused


def test_the_advance_cap_leaves_out_the_pause_zone_stop(paused_drive):
    # The Pause zone's stop is set in the step that enters TURN; the advance
    # cap counts only the driving after it.
    turn_step(paused_drive, 1.0, mid(1), ROAD.yaw_deg, SignType.RIGHT)
    assert turn_step(paused_drive, 1.03, mid(2), ROAD.yaw_deg) == State.TURN
    assert paused_drive.paused
    t = 1.03
    while t < 1.03 + config.TURN_ADVANCE_MAX_S + 0.05:
        t += 0.03
        turn_step(paused_drive, t, -0.3, ROAD.yaw_deg)
    assert paused_drive.state == State.TURN                   # 4 s on the clock, 2 of them paused
    while t < 1.03 + PAUSE + config.TURN_ADVANCE_MAX_S + 0.1:
        t += 0.03
        turn_step(paused_drive, t, -0.3, ROAD.yaw_deg)
    assert paused_drive.state == State.SAFE_STOP
    assert paused_drive.stop_reason == "advance did not reach the junction centre"


# ---------------------------------------------------------------- closed loop

def test_closed_straight_run_pauses_at_every_zone_and_speaks_each(capsys, tmp_path):
    from test_main import drain
    from test_operator import ready
    ui_q = queue.Queue()
    zones, states, s_end, paused = run_quiz(-1.6, 40.0, capsys, mode=UiCommand.MODE_DRIVE_PAUSED,
                                            voter=FixedVoter(SignType.STRAIGHT), ui_q=ui_q)
    assert states[:4] == [State.LANE_FOLLOW, State.APPROACH, State.CROSS, State.REACQUIRE]
    assert State.SAFE_STOP not in states and s_end >= config.LOCATION_PASS_END_M
    assert paused == pytest.approx(6 * PAUSE * config.CONTROL_HZ, abs=6 * 2)   # six, as the quiz
    assert "DECIDE: STRAIGHT" in capsys.readouterr().out
    packets = drain(ui_q)
    assert strips_shown(packets) == whole_pass_strips()
    ann, player = ready(tmp_path)
    for p in packets:
        ann.update(p, p.t)
    for t in range(10):
        ann.update(packets[-1], packets[-1].t + 1 + t)
    assert [p for p in player.played if p.startswith("zone_")] == \
        ["zone_READ_SIGN", "zone_PAUSE", "zone_ENTERING", "zone_TURN", "zone_EXITING", "zone_CONTINUE"]
    assert [p for p in player.played if p.startswith("state_")] == ["state_CROSS"]   # no Lane reacquired


def test_closed_pause_sign_holds_then_crosses(capsys):
    zones, states, s_end, _ = run_quiz(-1.6, 40.0, capsys, mode=UiCommand.MODE_DRIVE_PAUSED,
                                       voter=FixedVoter(SignType.PAUSE))
    assert states[:5] == [State.LANE_FOLLOW, State.APPROACH, State.STOP_HOLD, State.CROSS,
                          State.REACQUIRE]
    assert State.SAFE_STOP not in states and s_end >= config.LOCATION_PASS_END_M
    pause_s = next(s for zone, s in zones if zone.name == "PAUSE")
    assert pause_s == pytest.approx(B[1], abs=0.03)


@pytest.mark.parametrize("sign,direction", [(SignType.LEFT, 1), (SignType.RIGHT, -1)])
def test_closed_turns_finish_as_in_drive(sign, direction, capsys):
    states, phases, poses, sys_ = run_turn(sign, short_m=LEFT_PIVOT1_SHORT_M if direction > 0 else ESTIMATE_SHORT_M,
                                           mode=UiCommand.MODE_DRIVE_PAUSED)
    assert sys_.behaviour.mode == RunMode.DRIVE_PAUSED
    assert states == [State.LANE_FOLLOW, State.APPROACH, State.TURN, State.REACQUIRE]
    assert phases == (["advance", "pivot1", "diagonal", "pivot"] if direction > 0 else ["advance", "pivot"])
    x, y, yaw = poses[-1]
    assert abs(x) < 0.05                                      # on the new road's line, as in DRIVE
    assert f"DECIDE: {sign.name}" in capsys.readouterr().out

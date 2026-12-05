"""Junctions in DRIVE (turn plan step 1; decisions 004, 005, 008, 009, 020):
APPROACH as a pass starts, DECIDE on reaching the PAUSE zone and resolved in
the same step, STOP_HOLD for a PAUSE sign, CROSS for STRAIGHT and for no
sign. LEFT and RIGHT stop safely until the turn is built (turn step 2).
Scripted locations, then closed loop through main's control_step on
synthetic junction frames. No robot needed."""
import os
import sys
import threading

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from behavior.state_machine import Behaviour  # noqa: E402
from robot_types import SignType, SignVote, State, UiCommand  # noqa: E402
from test_intersection_quiz import B, loc, mid, run_quiz  # noqa: E402


def vote(sign):
    return SignVote(sign, None, 0.0) if sign is not None else None


def drive_step(beh, now, s=None, sign=None, commands=()):
    # One loop in DRIVE with the location for s and the voted sign.
    from test_intersection_quiz import lane
    return beh.step(None, None, lane(0.9, now), None, vote(sign), None, list(commands), False,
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

@pytest.mark.parametrize("sign", [SignType.STRAIGHT, SignType.NONE, None])
def test_straight_and_no_sign_cross_in_the_same_step(drive, sign):
    # STRAIGHT -> CROSS (005); NONE or no vote -> DEFAULT_ACTION, STRAIGHT (004).
    assert config.DEFAULT_ACTION == "STRAIGHT"
    assert to_pause_zone(drive, sign) == State.CROSS          # no loop in DECIDE (020)
    assert not drive.paused                                   # no judging pause in DRIVE
    assert drive_step(drive, 2.0, mid(4), sign) == State.CROSS
    assert drive_step(drive, 2.5, B[5] + 0.02, sign) == State.REACQUIRE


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


@pytest.mark.parametrize("sign", [SignType.LEFT, SignType.RIGHT])
def test_turns_stop_safely_until_built(drive, sign):
    assert to_pause_zone(drive, sign) == State.SAFE_STOP
    assert drive.stop_reason == "turn not built"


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


# ---------------------------------------------------------------- closed loop

class FixedVoter:
    # A SignVoter stand-in that has decided on one sign.
    def __init__(self, sign):
        self.sign = sign

    def add(self, obs):
        pass

    def reset(self):
        pass

    def decided(self):
        return vote(self.sign)


def test_drive_run_crosses_a_straight_junction(capsys):
    zones, states, s_end, paused = run_quiz(-1.6, 40.0, capsys, mode=UiCommand.MODE_DRIVE,
                                            voter=FixedVoter(SignType.STRAIGHT))
    assert states[:4] == [State.LANE_FOLLOW, State.APPROACH, State.CROSS, State.REACQUIRE]
    assert State.SAFE_STOP not in states and State.IDLE not in states
    assert paused == 0 and s_end >= config.LOCATION_PASS_END_M
    out = capsys.readouterr().out
    assert "DECIDE: STRAIGHT" in out
    assert not any(line.startswith("Zone: ") for line in out.splitlines())   # quiz only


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

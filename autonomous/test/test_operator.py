"""PS5 controller and announcer in the operator process (docs/DESIGN.md,
Display and operator controls). No controller, speaker or robot needed: the
controller and sound player are fakes, phrases are rendered as tones."""
import math
import os
import queue
import shutil
import struct
import sys
import time
import types
import wave

import pygame
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from robot_types import LaneEstimate, LocationObs, RunMode, SignType, SignVote, State, UiCommand, Zone  # noqa: E402
from test_intersection_quiz import ORDER  # noqa: E402
from test_ui import bare_packet, screen_at, tap  # noqa: E402
from ui import announcer as announcer_mod  # noqa: E402
from ui.announcer import Announcer, render_phrase, wav_seconds  # noqa: E402
from ui.gamepad import Gamepad  # noqa: E402
from ui.link import read_commands  # noqa: E402
from ui.screen import _read_input  # noqa: E402

os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
os.environ.setdefault("SDL_AUDIODRIVER", "dummy")


# ---------------------------------------------------------------- gamepad

class FakePS5:
    """PS5_Controller's interface as Gamepad uses it. `held` is the set of
    control_request keys check_controls sets, every call (a held button)."""

    def __init__(self, keys=("reqCross", "reqCircle", "reqTriangle", "reqSquare", "reqOptions",
                             "reqL1")):
        self.joystick = None
        self.control_request = {k: False for k in keys}
        self.held = set()
        self.fail = False

    def check_controls(self):
        if self.fail:
            raise pygame.error("device gone")
        for k in self.held:
            self.control_request[k] = True

    def reset_controller_state(self):
        for k in self.control_request:
            self.control_request[k] = False


class FakeJoystick:
    def __init__(self, index):
        self.index = index

    def init(self):
        pass

    def get_name(self):
        return "fake DualSense"


def event(kind, **kw):
    return pygame.event.Event(kind, **kw)


@pytest.fixture
def pad(monkeypatch):
    # A Gamepad on a fake controller, with one joystick attached.
    monkeypatch.setattr(pygame.joystick, "Joystick", FakeJoystick)
    ps5 = FakePS5()
    gamepad = Gamepad(config, controller=ps5)
    gamepad._attach(0)
    return gamepad, ps5


def press(gamepad, ps5, key):
    # One tap: pressed this cycle, released before the next.
    ps5.held = {key}
    out = gamepad.poll([])
    ps5.held = set()
    gamepad.poll([event(pygame.JOYBUTTONUP, button=0, joy=0, instance_id=0)])
    return out


def test_each_button_sends_its_command(pad):
    gamepad, ps5 = pad
    assert press(gamepad, ps5, "reqTriangle") == [UiCommand.RECORD]     # decision 050
    assert press(gamepad, ps5, "reqOptions") == [UiCommand.NEXT_VIEW]
    assert press(gamepad, ps5, "reqSquare") == [UiCommand.MODE_DRIVE_PAUSED]   # decision 057
    assert press(gamepad, ps5, "reqCircle") == [UiCommand.OVERRIDE]            # decision 059
    for freed in ("reqL1",):                                    # not in PS5_BUTTONS
        assert press(gamepad, ps5, freed) == []


def test_dpad_picks_a_station_mode(pad):
    # Decision 050: Left Station 2, Up Station 3, Right DRIVE (Stations 4
    # and 5), Down Sign Reading; each once until the hat is back at centre.
    gamepad, ps5 = pad
    centre = event(pygame.JOYHATMOTION, joy=0, instance_id=0, hat=0, value=(0, 0))
    for key, command in (("reqArrowLeft", UiCommand.MODE_MANUAL),
                         ("reqArrowUp", UiCommand.MODE_LANE),
                         ("reqArrowRight", UiCommand.MODE_DRIVE),
                         ("reqArrowDown", UiCommand.MODE_SIGNS)):
        ps5.held = {key}
        assert gamepad.poll([]) == [command]
        assert gamepad.poll([]) == []                 # still held
        ps5.held = set()
        gamepad.poll([centre])
    assert UiCommand.MODE_INTERSECTION not in [UiCommand[c] for c in config.PS5_BUTTONS.values()]


def test_cross_is_start_and_r1_is_stop(pad):
    # Decision 016: Cross only ever sends START (obeyed in IDLE and
    # SAFE_STOP), R1 only ever sends STOP.
    gamepad, ps5 = pad
    assert press(gamepad, ps5, "reqCross") == [UiCommand.START]
    assert press(gamepad, ps5, "reqR1") == [UiCommand.STOP]


def test_held_button_counts_once_until_released(pad):
    # PS5_Controller repeats a held button every 0.5 s: a held button sends
    # its command once.
    gamepad, ps5 = pad
    ps5.held = {"reqCross"}
    assert gamepad.poll([]) == [UiCommand.START]
    for _ in range(20):
        assert gamepad.poll([]) == []
    ps5.held = set()
    gamepad.poll([event(pygame.JOYBUTTONUP, button=0, joy=0, instance_id=0)])
    ps5.held = {"reqCross"}
    assert gamepad.poll([]) == [UiCommand.START]


def test_no_controller_returns_at_once():
    ps5 = FakePS5()
    ps5.held = {"reqCross"}                  # would press, but nothing is attached
    gamepad = Gamepad(config, controller=ps5)
    gamepad._detach("test")
    t0 = time.perf_counter()
    for _ in range(100):
        assert gamepad.poll([]) == []
    assert time.perf_counter() - t0 < 0.05


def test_lost_controller_is_dropped_then_reattached(pad, monkeypatch):
    gamepad, ps5 = pad
    ps5.fail = True
    assert gamepad.poll([]) == [] and ps5.joystick is None
    ps5.fail = False
    monkeypatch.setattr(pygame.joystick, "get_count", lambda: 0)
    gamepad.poll([event(pygame.JOYDEVICEREMOVED, instance_id=0)])
    assert ps5.joystick is None
    ps5.held = {"reqArrowDown"}
    assert gamepad.poll([event(pygame.JOYDEVICEADDED, device_index=0)]) == \
        [UiCommand.MODE_SIGNS]
    assert ps5.joystick.index == 0


def test_course_controller_loads_without_a_controller():
    # The real PS5_Controller from manual/ (initialize_controller is not called).
    gamepad = Gamepad(config)
    assert gamepad.ps5 is not None and type(gamepad.ps5).__name__ == "PS5_Controller"
    if gamepad.ps5.joystick is None:
        assert gamepad.poll([]) == []


def test_taps_and_ps5_buttons_both_reach_main(pad):
    gamepad, ps5 = pad
    screen, _ = screen_at(0.0)
    screen.update(bare_packet(state=State.IDLE))
    cmd_q = queue.Queue()
    ps5.held = {"reqArrowDown"}
    _read_input([tap("start")], screen, gamepad, cmd_q)
    assert read_commands(cmd_q) == [UiCommand.START, UiCommand.MODE_SIGNS]
    view = screen.view
    ps5.held = {"reqOptions"}
    gamepad.latched.clear()
    _read_input([], screen, gamepad, cmd_q)
    assert screen.view != view and read_commands(cmd_q) == []    # NEXT_VIEW stays in the UI


# ---------------------------------------------------------------- announcer

def tone(path, seconds=0.5, rate=16000):
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(b"".join(struct.pack("<h", int(8000 * math.sin(i / 8)))
                               for i in range(int(seconds * rate))))


class FakeRender:
    def __init__(self, fail=()):
        self.texts, self.fail = [], set(fail)

    def __call__(self, text, path, cfg):
        if text in self.fail:
            raise FileNotFoundError("text2wave")
        self.texts.append(text)
        tone(path)


class FakePlayer:
    def __init__(self):
        self.played, self.closed = [], False
        self.log = []                    # every call in order: ("play", path), ("volume", v), ("stop",)

    def play_audio(self, path):
        self.played.append(os.path.basename(path).rsplit("_", 1)[0])
        self.log.append(("play", path))

    def set_volume(self, volume):
        self.log.append(("volume", volume))

    def stop_sound(self):
        self.log.append(("stop",))

    def close(self):
        self.closed = True


def cfg_in(folder, **kw):
    return types.SimpleNamespace(**{**{k: getattr(config, k) for k in dir(config) if k.isupper()},
                                    "AUDIO_DIR": str(folder), **kw})


def ready(tmp_path, render=None, rng=None, **kw):
    player = FakePlayer()
    ann = Announcer(cfg_in(tmp_path, **kw), make_player=lambda cfg: player,
                    render=render or FakeRender(), rng=rng)
    ann.prepare()
    return ann, player


def loc(zone, dist=0.5):
    return LocationObs(zone, False, False, dist, 1.0, "dashes", 0.0)


def vote(sign):
    return SignVote(sign, (10, 10, 40, 30), 0.0)


def test_prepare_renders_each_phrase_once_and_reuses_it(tmp_path):
    render = FakeRender()
    ready(tmp_path, render)
    assert sorted(render.texts) == sorted([*config.SIGN_PHRASES.values(),
                                           *config.ZONE_PHRASES.values(),
                                           *config.DRIVE_SPOKEN_ZONES.values(),
                                           *config.STATE_PHRASES.values(),
                                           *config.STOP_REASON_PHRASES.values()])
    again = FakeRender()
    ready(tmp_path, again)
    assert again.texts == []
    changed = FakeRender()
    ready(tmp_path, changed, SIGN_PHRASES={**config.SIGN_PHRASES, "LEFT": "Turn left"})
    assert changed.texts == ["Turn left"]


def test_new_voted_sign_is_spoken_once(tmp_path):
    ann, player = ready(tmp_path)
    for t in range(5):
        ann.update(bare_packet(sign_vote=vote(SignType.LEFT)), 10.0 + t)
    assert player.played == ["sign_LEFT"]
    ann.update(bare_packet(sign_vote=None), 20.0)                  # vote cleared
    ann.update(bare_packet(sign_vote=vote(SignType.LEFT)), 21.0)   # shown again
    ann.update(bare_packet(sign_vote=vote(SignType.PAUSE)), 22.0)  # another sign wins
    assert player.played == ["sign_LEFT", "sign_LEFT", "sign_PAUSE"]


def test_finished_is_spoken_once_on_entering_it(tmp_path):
    # Decision 041: the end of the course is spoken as FINISHED is entered;
    # other states are silent, and a new run's FINISHED is spoken again.
    ann, player = ready(tmp_path)
    for i, state in enumerate((State.APPROACH, State.FINISHED, State.FINISHED, State.IDLE,
                               State.LANE_FOLLOW, State.FINISHED)):
        ann.update(bare_packet(state=state), 10.0 + 5 * i)
    assert player.played == ["state_FINISHED", "state_FINISHED"]


def states_spoken(tmp_path, steps, mode=RunMode.DRIVE, dt=0.03):
    # Feeds one packet per (state, extra fields) step, dt apart (one control
    # loop), then lets every queued phrase play. Returns what was played.
    ann, player = ready(tmp_path)
    t = 10.0
    for state, kw in steps:
        ann.update(bare_packet(t=t, state=state, mode=mode, **kw), t)
        t += dt
    for i in range(20):
        ann.update(None, t + 2.0 * (i + 1))
    return player.played


def test_actions_are_spoken_through_a_turn(tmp_path):
    # Decision 045: the direction comes in the packet; each change is spoken
    # however close together, in order (never dropped). LANE_FOLLOW at the
    # start and APPROACH are silent.
    played = states_spoken(tmp_path, [(State.IDLE, {}), (State.LANE_FOLLOW, {}), (State.APPROACH, {}),
                                      (State.TURN, {"turn_direction": -1}), (State.REACQUIRE, {}),
                                      (State.LANE_FOLLOW, {}), (State.APPROACH, {}),
                                      (State.TURN, {"turn_direction": 1})])
    # Lane reacquired is not spoken in DRIVE (decision 056).
    assert played == ["state_TURN_RIGHT", "state_REACQUIRE_FROM_TURN", "state_TURN_LEFT"]


def test_pause_then_continuing_and_going_straight(tmp_path):
    pause = states_spoken(tmp_path, [(State.APPROACH, {}), (State.STOP_HOLD, {}), (State.CROSS, {}),
                                     (State.REACQUIRE, {}), (State.LANE_FOLLOW, {})])
    assert pause == ["state_STOP_HOLD", "state_CROSS_FROM_STOP_HOLD"]
    straight = states_spoken(tmp_path, [(State.APPROACH, {}), (State.CROSS, {}), (State.REACQUIRE, {})])
    assert straight == ["state_CROSS"]                      # spoken as it drives on; REACQUIRE silent


def test_recovery_pivot_is_spoken_once_as_it_starts(tmp_path):
    played = states_spoken(tmp_path, [(State.LANE_FOLLOW, {}), (State.LANE_FOLLOW, {"recovering": True}),
                                      (State.LANE_FOLLOW, {"recovering": True}), (State.LANE_FOLLOW, {}),
                                      (State.LANE_FOLLOW, {"recovering": True})])
    assert played == ["state_RECOVERING", "state_RECOVERING"]


def test_lane_search_is_spoken_on_entry_and_recovery(tmp_path):
    # Decision 049: SEARCH on entry, LANE_FOLLOW_FROM_SEARCH on recovery.
    played = states_spoken(tmp_path, [(State.LANE_FOLLOW, {}), (State.SEARCH, {}), (State.LANE_FOLLOW, {}),
                                      (State.REACQUIRE, {}), (State.SEARCH, {}),
                                      (State.SAFE_STOP, {"stop_reason": "lane lost"})])
    assert played == ["state_SEARCH", "state_LANE_FOLLOW_FROM_SEARCH", "state_SEARCH", "stop_lane_lost"]


def test_search_hold_and_its_end_are_spoken(tmp_path):
    # Decision 059: SEARCH says it holds heading on entry; the hold ending
    # without the lane says the stopped search has begun; the pivot ending
    # is silent; the override restarting the hold says SEARCH again.
    played = states_spoken(tmp_path, [(State.LANE_FOLLOW, {}), (State.SEARCH, {"search_phase": "hold"}),
                                      (State.SEARCH, {"search_phase": "hold"}),
                                      (State.SEARCH, {"search_phase": "pivot"}),
                                      (State.SEARCH, {"search_phase": "wait"}),
                                      (State.SEARCH, {"search_phase": "hold", "override": True}),
                                      (State.LANE_FOLLOW, {"override": True})])
    assert played == ["state_SEARCH", "state_SEARCH_PIVOT", "state_OVERRIDE_ON", "state_SEARCH",
                      "state_LANE_FOLLOW_FROM_SEARCH"]
    assert config.STATE_PHRASES["SEARCH"] == "Lane lost, holding heading"
    assert config.STATE_PHRASES["SEARCH_PIVOT"] == "Searching for the lane"


@pytest.mark.parametrize("mode", list(RunMode))
def test_override_is_spoken_in_every_mode(tmp_path, mode):
    played = states_spoken(tmp_path, [(State.IDLE, {}), (State.IDLE, {"override": True}),
                                      (State.IDLE, {"override": True}), (State.IDLE, {})], mode)
    assert played == ["state_OVERRIDE_ON", "state_OVERRIDE_OFF"]


def test_safe_stop_speaks_its_reason_in_every_mode(tmp_path):
    for mode in RunMode:
        played = states_spoken(tmp_path, [(State.LANE_FOLLOW, {}),
                                          (State.SAFE_STOP, {"stop_reason": "lane lost"})], mode)
        assert played == ["stop_lane_lost"], mode
    unknown = states_spoken(tmp_path, [(State.CROSS, {}), (State.SAFE_STOP, {"stop_reason": "new fault"})])
    assert unknown[-1] == "state_SAFE_STOP"


@pytest.mark.parametrize("mode, spoken", [
    (RunMode.QUIZ_INTERSECTION, ["state_FINISHED"]),
    (RunMode.LANE_CENTRE, ["state_CROSS", "state_LANE_FOLLOW_FROM_REACQUIRE", "state_RECOVERING",
                           "state_SEARCH", "state_LANE_FOLLOW_FROM_SEARCH", "state_FINISHED"])])
def test_actions_are_spoken_in_drive_modes_only(tmp_path, mode, spoken):
    # The intersection quiz speaks its zones as before: no action phrases.
    # Lane Centering speaks them as DRIVE does (decision 051).
    played = states_spoken(tmp_path, [(State.LANE_FOLLOW, {}), (State.APPROACH, {}), (State.CROSS, {}),
                                      (State.REACQUIRE, {}), (State.LANE_FOLLOW, {}),
                                      (State.LANE_FOLLOW, {"recovering": True}), (State.SEARCH, {}),
                                      (State.LANE_FOLLOW, {}), (State.FINISHED, {})], mode)
    assert played == spoken


def offsets_spoken(tmp_path, laterals, mode=RunMode.LANE_CENTRE, dt=1.0 / 30, **kw):
    # One LANE_FOLLOW packet per lateral (m; None: no measurement), dt apart;
    # then every queued phrase plays. Returns the offset phrases played.
    ann, player = ready(tmp_path)
    t = 10.0
    for x in laterals:
        ann.update(bare_packet(t=t, state=State.LANE_FOLLOW, mode=mode,
                               lane=LaneEstimate(x, 0.0, 0.9, t), **kw), t)
        t += dt
    for i in range(10):
        ann.update(None, t + 2.0 * (i + 1))
    return [p for p in player.played if p in ("state_CORRECTING_LEFT", "state_CORRECTING_RIGHT",
                                              "state_CENTRED")]


def hold(x, seconds, dt=1.0 / 30):
    return [x] * int(round(seconds / dt))


@pytest.mark.parametrize("side, phrase", [(1, "state_CORRECTING_LEFT"), (-1, "state_CORRECTING_RIGHT")])
def test_offset_start_speaks_correcting_then_centred_once(tmp_path, side, phrase):
    # Decision 053: right of the line (+) steers left. A gap with no lateral
    # changes nothing.
    laterals = hold(side * 0.10, 0.5) + [None] * 3 + hold(side * 0.04, 0.5) + hold(side * 0.01, 1.0)
    assert offsets_spoken(tmp_path, laterals) == [phrase, "state_CENTRED"]


def test_no_chatter_at_either_limit(tmp_path):
    # Wavering across OFF_CENTRE_M never holds past it for OFF_CENTRE_S, and
    # across CENTRED_M never holds inside it for CENTRED_S; nor does a glitch.
    off, near = config.OFF_CENTRE_M, config.CENTRED_M
    waver = [off + 0.002, off - 0.002] * 30
    glitch = [0.0] * 10 + hold(0.20, config.OFF_CENTRE_S - 0.1) + [0.0] * 10
    settle = [near + 0.002, near - 0.002] * 30
    laterals = waver + glitch + hold(0.08, 0.5) + settle + hold(0.0, config.CENTRED_S + 0.1) + waver
    assert offsets_spoken(tmp_path, laterals) == ["state_CORRECTING_LEFT", "state_CENTRED"]


@pytest.mark.parametrize("mode, kw", [(RunMode.DRIVE, {}), (RunMode.QUIZ_INTERSECTION, {}),
                                      (RunMode.LANE_CENTRE, {"location": loc(Zone.CONTINUE, 1.0)}),
                                      (RunMode.LANE_CENTRE, {"recovering": True})])
def test_offsets_are_silent_outside_lane_centring_lane_follow(tmp_path, mode, kw):
    # Other modes, a junction pass, the recovery pivot (SEARCH: a different state).
    laterals = hold(0.10, 1.0) + hold(0.0, 1.0)
    assert offsets_spoken(tmp_path, laterals, mode, **kw) == []


def test_action_phrase_goes_before_a_waiting_zone(tmp_path):
    ann, player = ready(tmp_path)
    ann.update(bare_packet(mode=EVERY_ZONE, state=State.APPROACH, location=loc(Zone.CONTINUE)), 9.0)
    ann.update(bare_packet(mode=EVERY_ZONE, state=State.APPROACH, location=loc(Zone.READ_SIGN)), 10.0)    # playing
    ann.update(bare_packet(mode=EVERY_ZONE, state=State.APPROACH, location=loc(Zone.PAUSE)), 10.1)        # waits
    ann.update(bare_packet(mode=EVERY_ZONE, state=State.STOP_HOLD, location=loc(Zone.PAUSE)), 10.2)       # waits, goes first
    for t in (11.0, 12.0, 13.0):
        ann.update(None, t)
    assert player.played == ["zone_READ_SIGN", "state_STOP_HOLD", "zone_PAUSE"]


def test_every_safe_stop_reason_has_a_phrase():
    # The reasons are text in behavior/state_machine.py: each one given to
    # SAFE_STOP (_enter, _fault, _check_safety's returns) needs a phrase.
    import ast
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "behavior", "state_machine.py")
    tree = ast.parse(open(path).read())

    def texts(node):
        # The text an expression can give: a string, or either branch of "a if c else b".
        if isinstance(node, ast.IfExp):
            return texts(node.body) | texts(node.orelse)
        return {node.value} if isinstance(node, ast.Constant) and isinstance(node.value, str) else set()
    reasons = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and any(getattr(t, "attr", None) == "_fault" for t in node.targets):
            reasons |= texts(node.value)
        elif isinstance(node, ast.Call) and getattr(node.func, "attr", None) == "_enter" \
                and len(node.args) == 3 and "SAFE_STOP" in ast.dump(node.args[0]):
            reasons |= texts(node.args[2])
        elif isinstance(node, ast.FunctionDef) and node.name == "_check_safety":
            reasons |= {r.value.value for r in ast.walk(node)
                        if isinstance(r, ast.Return) and isinstance(r.value, ast.Constant)
                        and isinstance(r.value.value, str)}
    assert len(reasons) >= 13
    assert reasons <= set(config.STOP_REASON_PHRASES), reasons - set(config.STOP_REASON_PHRASES)


EVERY_ZONE = RunMode.DRIVE_PAUSED        # a mode that speaks every zone (DRIVE: 052, LANE_CENTRE: 058)


def test_drive_and_lane_centre_speak_only_their_zones_every_mode_else_all(tmp_path):
    # Decision 052: DRIVE speaks DRIVE_SPOKEN_ZONES (Entering and Exiting,
    # without "intersection": 060); 058: Lane Centering none; the quiz and
    # Drive with Pauses every zone, in ZONE_PHRASES' words.
    for mode in (RunMode.DRIVE, RunMode.LANE_CENTRE, RunMode.QUIZ_INTERSECTION, RunMode.DRIVE_PAUSED):
        ann, player = ready(tmp_path)
        for i, zone in enumerate(ORDER):
            ann.update(bare_packet(mode=mode, location=loc(zone)), 10.0 + 3 * i)
        ann.update(None, 40.0)
        every = [f"zone_{z.name}" for z in ORDER[1:]]
        if mode == RunMode.DRIVE:
            assert player.played == ["drive_zone_ENTERING", "drive_zone_EXITING"]
            assert config.DRIVE_SPOKEN_ZONES == {"ENTERING": "Entering", "EXITING": "Exiting"}
        elif mode == RunMode.LANE_CENTRE:
            assert player.played == []
        else:
            assert player.played == every, mode


def test_zone_changes_are_spoken_in_order(tmp_path):
    # The first zone of a pass (Continue travel, before Read the sign) is the
    # baseline, not news; no pass at all is silent.
    ann, player = ready(tmp_path)
    ann.update(bare_packet(mode=EVERY_ZONE, location=loc(Zone.CONTINUE, None)), 8.0)       # no pass yet
    zones = (Zone.CONTINUE, Zone.READ_SIGN, Zone.READ_SIGN, Zone.PAUSE, Zone.ENTERING)
    for i, zone in enumerate(zones):
        ann.update(bare_packet(mode=EVERY_ZONE, location=loc(zone)), 10.0 + 2 * i)
    ann.update(bare_packet(mode=EVERY_ZONE, location=None), 20.0)
    assert player.played == ["zone_READ_SIGN", "zone_PAUSE", "zone_ENTERING"]


def test_a_pass_starting_mid_zone_is_not_announced_until_it_changes(tmp_path):
    ann, player = ready(tmp_path)
    ann.update(bare_packet(mode=EVERY_ZONE, location=loc(Zone.READ_SIGN)), 10.0)
    ann.update(bare_packet(mode=EVERY_ZONE, location=loc(Zone.PAUSE)), 12.0)
    assert player.played == ["zone_PAUSE"]


def test_phrases_never_overlap(tmp_path):
    # Zone and sign in one packet: the sign waits for the zone's length + gap.
    ann, player = ready(tmp_path)
    ann.update(bare_packet(mode=EVERY_ZONE, location=loc(Zone.CONTINUE)), 9.0)            # pass baseline
    packet = bare_packet(mode=EVERY_ZONE, location=loc(Zone.READ_SIGN), sign_vote=vote(SignType.RIGHT))
    ann.update(packet, 10.0)
    assert player.played == ["zone_READ_SIGN"]
    ann.update(packet, 10.0 + 0.5 + config.AUDIO_GAP_S - 0.01)
    assert player.played == ["zone_READ_SIGN"]
    ann.update(packet, 10.0 + 0.5 + config.AUDIO_GAP_S)
    assert player.played == ["zone_READ_SIGN", "sign_RIGHT"]


def test_newer_value_replaces_one_still_waiting(tmp_path):
    ann, player = ready(tmp_path)
    ann.update(bare_packet(mode=EVERY_ZONE, location=loc(Zone.CONTINUE)), 9.0)            # pass baseline
    ann.update(bare_packet(mode=EVERY_ZONE, location=loc(Zone.READ_SIGN)), 10.0)
    ann.update(bare_packet(mode=EVERY_ZONE, location=loc(Zone.READ_SIGN), sign_vote=vote(SignType.LEFT)), 10.1)
    ann.update(bare_packet(mode=EVERY_ZONE, location=loc(Zone.READ_SIGN), sign_vote=vote(SignType.RIGHT)), 10.2)
    ann.update(bare_packet(mode=EVERY_ZONE, location=loc(Zone.READ_SIGN), sign_vote=vote(SignType.RIGHT)), 11.0)
    assert player.played == ["zone_READ_SIGN", "sign_RIGHT"]


def test_failed_render_or_player_leaves_it_silent(tmp_path):
    ann, player = ready(tmp_path, FakeRender(fail={config.SIGN_PHRASES["LEFT"]}))
    ann.update(bare_packet(sign_vote=vote(SignType.LEFT)), 10.0)
    ann.update(bare_packet(sign_vote=vote(SignType.STRAIGHT)), 11.0)
    assert player.played == ["sign_STRAIGHT"]

    def no_sound(cfg):
        raise RuntimeError("no audio device")
    silent = Announcer(cfg_in(tmp_path), make_player=no_sound, render=FakeRender())
    silent.prepare()
    silent.update(bare_packet(sign_vote=vote(SignType.LEFT)), 10.0)    # no error
    assert not silent.enabled
    silent.close()


def test_audio_disabled_renders_and_plays_nothing(tmp_path):
    render = FakeRender()
    ann, player = ready(tmp_path, render, AUDIO_ENABLED=False)
    ann.update(bare_packet(sign_vote=vote(SignType.LEFT)), 10.0)
    assert render.texts == [] and player.played == [] and not os.listdir(tmp_path)


def test_close_closes_the_player(tmp_path):
    ann, player = ready(tmp_path)
    ann.close()
    assert player.closed and ann.player is None
    ann.update(bare_packet(sign_vote=vote(SignType.LEFT)), 10.0)       # harmless after close


@pytest.mark.skipif(shutil.which("text2wave") is None, reason="text2wave not installed")
def test_text2wave_renders_a_wav(tmp_path):
    path = str(tmp_path / "left.wav")
    render_phrase("Left", path, config)
    assert 0.1 < wav_seconds(path) < 5.0 and not os.path.exists(path + ".tmp")


def test_course_sound_controller_opens_on_a_silent_driver(tmp_path):
    # The real USB_SoundController on SDL's dummy audio driver.
    pytest.importorskip("pydub")
    player = announcer_mod._course_player(config)
    try:
        path = str(tmp_path / "tone.wav")
        tone(path)
        player.play_audio(path)
        time.sleep(0.2)
    finally:
        player.stop_sound()
        player.close()

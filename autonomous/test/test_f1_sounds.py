"""Station 2's F1 sounds (decision 054): made at start-up, reused, replaced by a
dropped-in WAV; played at random every F1_INTERVAL_S while Manual Course is
selected in IDLE, never over a phrase, cut when the mode changes. No robot
needed (the real text2wave test is skipped without it)."""
import os
import random
import shutil
import sys
import wave

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from robot_types import RunMode, SignType, SignVote, State  # noqa: E402
from test_operator import FakeRender, ready, tone  # noqa: E402
from test_ui import bare_packet  # noqa: E402
from ui.announcer import render_phrase  # noqa: E402
from ui.f1_sounds import F1_RATE, F1Schedule, make_sound  # noqa: E402

LENGTHS_S = {"ENGINE_FLYBY": (2.0, 4.0), "GEAR_UPSHIFTS": (1.5, 3.5), "WHEEL_GUN": (0.5, 2.0),
             "BOX_BOX": (0.5, 4.0), "START_LIGHTS": (5.0, 9.0)}


def f1_folder(tmp_path):
    return os.path.join(str(tmp_path), config.F1_DIR)


def check_wavs(folder):
    for name, file_name in config.F1_FILES.items():
        with wave.open(os.path.join(folder, file_name), "rb") as w:
            assert (w.getnchannels(), w.getsampwidth(), w.getframerate()) == (1, 2, F1_RATE), name
            seconds = w.getnframes() / w.getframerate()
            x = np.frombuffer(w.readframes(w.getnframes()), "<i2")
        low, high = LENGTHS_S[name]
        assert low <= seconds <= high, (name, seconds)
        assert 0.5 < np.max(np.abs(x)) / 32767 <= 1.0, name          # loud, not empty


def test_each_sound_is_made_as_a_valid_wav(tmp_path):
    ann, _ = ready(tmp_path)
    assert set(ann.f1) == set(config.F1_FILES)
    check_wavs(f1_folder(tmp_path))


@pytest.mark.skipif(shutil.which("text2wave") is None, reason="needs text2wave (the Pi has it)")
def test_box_box_with_the_real_text2wave(tmp_path):
    path = str(tmp_path / config.F1_FILES["BOX_BOX"])
    make_sound("BOX_BOX", path, config, render_phrase)
    with wave.open(path, "rb") as w:
        assert (w.getnchannels(), w.getframerate()) == (1, F1_RATE)
        low, high = LENGTHS_S["BOX_BOX"]
        assert low <= w.getnframes() / F1_RATE <= high
    assert os.listdir(tmp_path) == [config.F1_FILES["BOX_BOX"]]       # the words' WAV is gone


def test_made_once_then_reused(tmp_path):
    ready(tmp_path)
    folder = f1_folder(tmp_path)
    before = {f: os.path.getmtime(os.path.join(folder, f)) for f in os.listdir(folder)}
    again = FakeRender()
    ann, _ = ready(tmp_path, render=again)
    assert again.texts == [] and set(ann.f1) == set(config.F1_FILES)
    assert {f: os.path.getmtime(os.path.join(folder, f)) for f in os.listdir(folder)} == before


def test_a_dropped_in_wav_is_used_instead(tmp_path):
    folder = f1_folder(tmp_path)
    os.makedirs(folder)
    mine = os.path.join(folder, config.F1_FILES["WHEEL_GUN"])
    tone(mine, seconds=1.25)
    original = open(mine, "rb").read()
    ann, _ = ready(tmp_path)
    assert ann.f1["WHEEL_GUN"] == (mine, pytest.approx(1.25))
    assert open(mine, "rb").read() == original


def test_an_added_name_plays_only_once_dropped_in(tmp_path):
    files = {**config.F1_FILES, "ONBOARD": "onboard.wav"}            # no generator for it
    ann, _ = ready(tmp_path, F1_FILES=files)
    assert set(ann.f1) == set(config.F1_FILES)
    tone(os.path.join(f1_folder(tmp_path), "onboard.wav"), seconds=2.0)
    ann, _ = ready(tmp_path, F1_FILES=files)
    assert ann.f1["ONBOARD"][1] == pytest.approx(2.0) and "ONBOARD" in ann.f1_schedule.names


def test_a_sound_that_fails_is_left_out(tmp_path):
    ann, _ = ready(tmp_path, render=FakeRender(fail={config.F1_BOX_BOX_TEXT}))
    assert set(ann.f1) == set(config.F1_FILES) - {"BOX_BOX"}
    assert not [f for f in os.listdir(f1_folder(tmp_path)) if f.endswith(".tmp")]


class Clocked:
    """Wraps a FakePlayer to note the time of each F1 sound started."""

    def __init__(self, ann, player):
        self.ann, self.player, self.starts = ann, player, []
        self.now = None
        original = player.play_audio

        def play(path):
            if os.path.basename(path) in config.F1_FILES.values():
                self.starts.append((self.now, os.path.basename(path)))
            original(path)
        player.play_audio = play

    def run(self, seconds, t0=10.0, dt=0.1, **kw):
        t = t0
        while t < t0 + seconds:
            self.now = t
            self.ann.update(bare_packet(t=t, state=kw.get("state", State.IDLE),
                                        mode=kw.get("mode", RunMode.MANUAL_COURSE)), t)
            t += dt
        return t


def test_random_sounds_stay_inside_the_interval_with_no_repeat(tmp_path):
    ann, player = ready(tmp_path, rng=random.Random(4))
    clock = Clocked(ann, player)
    clock.run(600.0)
    times = [t for t, _ in clock.starts]
    names = [n for _, n in clock.starts]
    low, high = config.F1_INTERVAL_S
    assert low <= times[0] - 10.0 <= high + 0.1                        # timed from the mode starting
    gaps = np.diff(times)
    assert gaps.min() >= low and gaps.max() <= high + 0.1
    assert all(a != b for a, b in zip(names, names[1:]))               # never twice in a row
    assert set(names) == set(config.F1_FILES.values())
    # each at F1_VOLUME, the phrases' volume back straight after
    for i, call in enumerate(player.log):
        if call[0] == "play" and os.path.basename(call[1]) in config.F1_FILES.values():
            assert player.log[i - 1] == ("volume", config.F1_VOLUME)
            assert player.log[i + 1] == ("volume", config.AUDIO_VOLUME)


@pytest.mark.parametrize("mode", [m for m in RunMode if m != RunMode.MANUAL_COURSE])
def test_nothing_plays_in_other_modes(tmp_path, mode):
    ann, player = ready(tmp_path, rng=random.Random(1))
    clock = Clocked(ann, player)
    clock.run(120.0, mode=mode)
    assert clock.starts == []


def test_the_schedule_starts_again_when_the_mode_comes_back(tmp_path):
    ann, player = ready(tmp_path, rng=random.Random(2))
    clock = Clocked(ann, player)
    t = clock.run(5.0)                                                 # Manual Course, nothing due yet
    t = clock.run(60.0, t0=t, mode=RunMode.DRIVE)
    assert clock.starts == []
    clock.run(30.0, t0=t)
    assert clock.starts and config.F1_INTERVAL_S[0] <= clock.starts[0][0] - t <= config.F1_INTERVAL_S[1] + 0.1


def test_a_mode_change_cuts_the_sound(tmp_path):
    ann, player = ready(tmp_path, rng=random.Random(3))
    clock = Clocked(ann, player)
    t = 10.0
    while not clock.starts:
        t = clock.run(0.1, t0=t)
    t = clock.run(0.5, t0=t)                                          # still playing (every sound > 1 s)
    t = clock.run(0.1, t0=t, mode=RunMode.DRIVE)
    assert player.log[-2:] == [("stop",), ("volume", config.AUDIO_VOLUME)]
    assert ann.busy_until <= t                                        # free for phrases at once


def test_never_over_a_phrase(tmp_path):
    # A sign phrase waiting when a sound is due goes first; a phrase that
    # comes during a sound waits for its end.
    ann, player = ready(tmp_path, rng=random.Random(5))
    clock = Clocked(ann, player)
    assert ann.f1_schedule.due_t is None                             # not Manual Course yet
    clock.run(0.1)
    due = ann.f1_schedule.due_t
    ann.update(bare_packet(t=due - 0.05, mode=RunMode.MANUAL_COURSE,
                           sign_vote=SignVote(SignType.LEFT, None, 0.0)), due - 0.05)
    assert player.played[-1] == "sign_LEFT"                          # the phrase plays first
    phrase_end = ann.busy_until
    clock.run(phrase_end - due + 1.0, t0=due)
    start, name = clock.starts[0]
    assert start >= phrase_end
    seconds = next(s for n, (p, s) in ann.f1.items() if os.path.basename(p) == name)
    ann.update(bare_packet(t=start + 0.1, mode=RunMode.MANUAL_COURSE,
                           sign_vote=SignVote(SignType.RIGHT, None, 0.0)), start + 0.1)
    assert player.played[-1] != "sign_RIGHT"                        # waits for the sound
    clock.run(seconds + config.AUDIO_GAP_S, t0=start + 0.15)
    assert player.played[-1] == "sign_RIGHT"


def test_schedule_alone():
    cfg = type("Cfg", (), {"F1_INTERVAL_S": (10.0, 25.0)})
    sched = F1Schedule(cfg, ["A"], random.Random(0))
    assert not sched.due(100.0)                                      # not started
    sched.start(0.0)
    assert 10.0 <= sched.due_t <= 25.0
    assert sched.take(sched.due_t) == "A" and sched.take(50.0) == "A"   # only one: repeats

"""Station 2's F1 sounds (decisions 054, 055): the owner's WAVs, none
generated; played at random every F1_INTERVAL_S while Manual Course is
selected in IDLE, never over a phrase, cut when the mode changes. No robot
needed."""
import os
import random
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from robot_types import RunMode, SignType, SignVote, State  # noqa: E402
from test_operator import ready, tone  # noqa: E402
from test_ui import bare_packet  # noqa: E402
from ui.f1_sounds import F1Schedule  # noqa: E402


def f1_folder(tmp_path):
    return os.path.join(str(tmp_path), config.F1_DIR)


def with_sounds(tmp_path, **kw):
    # The owner's WAVs stood in for by tones, 1.2-2.0 s; then ready().
    folder = f1_folder(tmp_path)
    os.makedirs(folder, exist_ok=True)
    for i, file_name in enumerate(config.F1_FILES.values()):
        tone(os.path.join(folder, file_name), seconds=1.2 + 0.2 * i)
    return ready(tmp_path, **kw)


def test_the_owners_wavs_are_used_as_they_are(tmp_path):
    ann, _ = with_sounds(tmp_path)
    folder = f1_folder(tmp_path)
    before = {f: open(os.path.join(folder, f), "rb").read() for f in os.listdir(folder)}
    assert {name: s for name, (_, s) in ann.f1.items()} == pytest.approx(
        {name: 1.2 + 0.2 * i for i, name in enumerate(config.F1_FILES)})
    assert {f: open(os.path.join(folder, f), "rb").read() for f in os.listdir(folder)} == before


def test_nothing_is_generated(tmp_path):
    # Decision 055: with no WAVs there are no sounds and no files, only a message.
    ann, _ = ready(tmp_path)
    assert ann.f1 == {} and not os.path.exists(f1_folder(tmp_path))
    run_for = Clocked(ann, _)
    run_for.run(60.0)
    assert run_for.starts == []


def test_a_missing_or_broken_wav_is_left_out(tmp_path, capsys):
    folder = f1_folder(tmp_path)
    os.makedirs(folder)
    tone(os.path.join(folder, config.F1_FILES["WHEEL_GUN"]), seconds=1.0)
    with open(os.path.join(folder, config.F1_FILES["BOX_BOX"]), "wb") as f:
        f.write(b"ID3 not a wav")                                    # an MP3 renamed
    ann, _ = ready(tmp_path)
    assert set(ann.f1) == {"WHEEL_GUN"} and ann.f1_schedule.names == ["WHEEL_GUN"]
    out = capsys.readouterr().out
    assert config.F1_FILES["BOX_BOX"] in out and config.F1_FILES["ENGINE_FLYBY"] in out


def test_an_added_name_is_played(tmp_path):
    files = {**config.F1_FILES, "ONBOARD": "onboard.wav"}
    os.makedirs(f1_folder(tmp_path))
    tone(os.path.join(f1_folder(tmp_path), "onboard.wav"), seconds=2.0)
    ann, _ = with_sounds(tmp_path, F1_FILES=files)
    assert ann.f1["ONBOARD"][1] == pytest.approx(2.0) and "ONBOARD" in ann.f1_schedule.names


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
    ann, player = with_sounds(tmp_path, rng=random.Random(4))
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
    ann, player = with_sounds(tmp_path, rng=random.Random(1))
    clock = Clocked(ann, player)
    clock.run(120.0, mode=mode)
    assert clock.starts == []


def test_the_schedule_starts_again_when_the_mode_comes_back(tmp_path):
    ann, player = with_sounds(tmp_path, rng=random.Random(2))
    clock = Clocked(ann, player)
    t = clock.run(5.0)                                                 # Manual Course, nothing due yet
    t = clock.run(60.0, t0=t, mode=RunMode.DRIVE)
    assert clock.starts == []
    clock.run(30.0, t0=t)
    assert clock.starts and config.F1_INTERVAL_S[0] <= clock.starts[0][0] - t <= config.F1_INTERVAL_S[1] + 0.1


def test_a_mode_change_cuts_the_sound(tmp_path):
    ann, player = with_sounds(tmp_path, rng=random.Random(3))
    clock = Clocked(ann, player)
    t = 10.0
    while not clock.starts:
        t = clock.run(0.1, t0=t)
    t = clock.run(0.5, t0=t)                                          # still playing (every sound >= 1.2 s)
    t = clock.run(0.1, t0=t, mode=RunMode.DRIVE)
    assert player.log[-2:] == [("stop",), ("volume", config.AUDIO_VOLUME)]
    assert ann.busy_until <= t                                        # free for phrases at once


def test_never_over_a_phrase(tmp_path):
    # A sign phrase waiting when a sound is due goes first; a phrase that
    # comes during a sound waits for its end.
    ann, player = with_sounds(tmp_path, rng=random.Random(5))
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

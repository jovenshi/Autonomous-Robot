"""Station 2's F1 sounds (decision 054), in the operator process.

prepare() makes each sound in F1_FILES once, into AUDIO_DIR/F1_DIR, at
start-up: generated here with numpy (no downloads), and "Box box" spoken by
text2wave (the phrases' render). A file that is already there is used as it
is: one generated on an earlier start, or a WAV of the same name dropped into
the folder by hand.

F1Schedule picks when and which: a random moment F1_INTERVAL_S after the last
sound started (or after the mode was picked), a random sound never the same
twice in a row. The announcer plays them through its own player, never over
a phrase, while the Manual Course mode is selected and the robot is in IDLE.

Each generator returns mono float samples in -1..1 at F1_RATE.
"""
import math
import os
import random
import wave

import numpy as np

F1_RATE = 22050                   # Hz; the mixer resamples to its own rate


# ---------------------------------------------------------------- building blocks

def _engine(freq_hz, harmonics=8):
    # An engine note from its firing frequency per sample: harmonics falling
    # off as 1/n, every other one a little stronger (a V6's rasp), plus grit.
    phase = 2 * math.pi * np.cumsum(freq_hz) / F1_RATE
    out = np.zeros_like(phase)
    for n in range(1, harmonics + 1):
        out += (1.3 if n % 2 == 0 else 1.0) / n * np.sin(n * phase)
    grit = np.random.default_rng(1).normal(0.0, 0.08, len(out))
    return out * (1.0 + grit)


def _tone(freq, seconds, fade_s=0.01):
    t = np.arange(int(seconds * F1_RATE)) / F1_RATE
    return np.sin(2 * math.pi * freq * t) * _fades(len(t), fade_s)


def _fades(n, fade_s):
    # A gain that rises over fade_s at the start and falls over it at the end.
    k = max(1, min(n // 2, int(fade_s * F1_RATE)))
    gain = np.ones(n)
    gain[:k] = np.linspace(0.0, 1.0, k)
    gain[-k:] = np.linspace(1.0, 0.0, k)
    return gain


def _silence(seconds):
    return np.zeros(int(seconds * F1_RATE))


def _band(x, low_hz, high_hz):
    # Keeps low_hz..high_hz (FFT mask): the radio's narrow band.
    spectrum = np.fft.rfft(x)
    f = np.fft.rfftfreq(len(x), 1.0 / F1_RATE)
    spectrum[(f < low_hz) | (f > high_hz)] = 0
    return np.fft.irfft(spectrum, len(x))


def _normalise(x, peak=0.9):
    top = np.max(np.abs(x)) if len(x) else 0.0
    return x * (peak / top) if top > 0 else x


# ---------------------------------------------------------------- the five sounds

def engine_flyby():
    # A car passing at 80 m/s, 10 m away, its engine at 12,000 rpm (V6: 600 Hz
    # firing): Doppler from high to low, loudest as it passes.
    t = np.arange(int(3.0 * F1_RATE)) / F1_RATE
    x = 80.0 * (t - 1.5)                          # along the track; 0 = closest
    dist = np.hypot(x, 10.0)
    approach = -x / dist                          # its speed's share towards us
    freq = 600.0 * 343.0 / (343.0 - 80.0 * approach)
    return _normalise(_engine(freq) / dist * _fades(len(t), 0.05))


def gear_upshifts():
    # Three upshifts: revs climb 8,000 -> 12,000 rpm in each gear, then drop
    # (a short cut in the sound) as the next gear goes in, each gear longer.
    parts = []
    for i, seconds in enumerate((0.55, 0.7, 0.9)):
        n = int(seconds * F1_RATE)
        rpm = np.linspace(8000.0 + 400 * i, 12000.0, n)
        parts += [_engine(rpm / 60 * 3) * _fades(n, 0.02), _silence(0.04)]
    return _normalise(np.concatenate(parts))


def wheel_gun():
    # A pit stop's wheel gun: two bursts of impacts (off, then on), each a
    # click every 1/30 s over a high whine.
    def burst(seconds):
        n = int(seconds * F1_RATE)
        t = np.arange(n) / F1_RATE
        clicks = np.random.default_rng(2).normal(0.0, 1.0, n) * np.exp(-((t * 30) % 1) * 12)
        return (_band(clicks, 800, 6000) + 0.3 * np.sin(2 * math.pi * 3200 * t)) * _fades(n, 0.01)
    return _normalise(np.concatenate([burst(0.35), _silence(0.25), burst(0.45)]))


def radio_box_box(speech):
    # The team radio: a two-tone beep, "Box box" (speech: samples at F1_RATE)
    # through a narrow band with a little hiss, and a closing click.
    beep = np.concatenate([_tone(1200, 0.08), _tone(1600, 0.08)])
    hiss = np.random.default_rng(3).normal(0.0, 0.03, len(speech))
    voice = np.clip(_normalise(_band(speech, 300, 3000)) * 1.4, -0.9, 0.9) + hiss
    return _normalise(np.concatenate([0.5 * beep, _silence(0.1), voice, _silence(0.05),
                                      0.4 * _tone(1600, 0.05)]))


def start_lights():
    # Five beeps a second apart as the lights come on, the lights out, and a
    # launch: revs from 10,000 to 13,000 rpm and on, fading away.
    beeps = [np.concatenate([_tone(880, 0.15), _silence(0.85)]) for _ in range(5)]
    n = int(2.0 * F1_RATE)
    rpm = 10000.0 + 3000.0 * np.sqrt(np.linspace(0.0, 1.0, n))
    launch = _normalise(_engine(rpm / 60 * 3)) * np.linspace(1.0, 0.3, n) * _fades(n, 0.02)
    return _normalise(np.concatenate(beeps + [_silence(0.3), launch]))


MAKERS = {"ENGINE_FLYBY": engine_flyby, "GEAR_UPSHIFTS": gear_upshifts,
          "WHEEL_GUN": wheel_gun, "START_LIGHTS": start_lights}   # BOX_BOX needs speech
GENERATED = set(MAKERS) | {"BOX_BOX"}   # the F1_FILES names made here; any other is drop-in only


# ---------------------------------------------------------------- files

def write_wav(path, samples):
    # Mono 16-bit at F1_RATE; written to a temporary name first, so an
    # interrupted write never leaves a broken WAV for a later start to reuse.
    tmp = path + ".tmp"
    with wave.open(tmp, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(F1_RATE)
        w.writeframes((np.clip(samples, -1.0, 1.0) * 32767).astype("<i2").tobytes())
    os.replace(tmp, path)


def read_wav(path):
    # A mono 16-bit WAV (text2wave's) -> float samples resampled to F1_RATE.
    with wave.open(path, "rb") as w:
        rate, data = w.getframerate(), w.readframes(w.getnframes())
        channels = w.getnchannels()
    x = np.frombuffer(data, "<i2").astype(float)[::channels] / 32768.0
    n = int(round(len(x) * F1_RATE / rate))
    return np.interp(np.arange(n) * rate / F1_RATE, np.arange(len(x)), x)


def make_sound(name, path, cfg, render):
    # Generates sound `name` (an F1_FILES key) into path; BOX_BOX speaks its
    # words with render (text, path, cfg), as the phrases are made.
    if name == "BOX_BOX":
        words = path + ".words.wav"
        render(cfg.F1_BOX_BOX_TEXT, words, cfg)
        try:
            write_wav(path, radio_box_box(read_wav(words)))
        finally:
            os.remove(words)
    else:
        write_wav(path, MAKERS[name]())


class F1Schedule:
    """When the next F1 sound is due, and which it is."""

    def __init__(self, cfg, names, rng=None):
        self.cfg, self.names = cfg, list(names)
        self.rng = rng or random.Random()
        self.due_t, self.last = None, None

    def start(self, now):
        # The mode was picked: the first sound F1_INTERVAL_S from now.
        self.due_t = now + self.rng.uniform(*self.cfg.F1_INTERVAL_S)

    def stop(self):
        self.due_t = None

    def due(self, now):
        return self.due_t is not None and now >= self.due_t and bool(self.names)

    def take(self, now):
        # The sound to play now (never the last one again, if there is
        # another); the next is due F1_INTERVAL_S after this one starts.
        choices = [n for n in self.names if n != self.last] or self.names
        self.last = self.rng.choice(choices)
        self.due_t = now + self.rng.uniform(*self.cfg.F1_INTERVAL_S)
        return self.last

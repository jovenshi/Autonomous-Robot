"""Speaks a change of zone, of the voted sign or of what the robot is doing,
in the operator process.

prepare() renders every phrase in SIGN_PHRASES, ZONE_PHRASES, DRIVE_SPOKEN_ZONES,
STATE_PHRASES and STOP_REASON_PHRASES to a WAV in
AUDIO_DIR once at start-up with text2wave (the voice USB_SoundController's own
text-to-speech uses). Each file is named after its text, so a phrase changed in
config.py is rendered again and an unchanged one is reused from the last run.
Playback goes through the course's USB_SoundController (not modified).

A zone is spoken when it changes from one zone to the next within a pass;
the first zone of a pass (Continue travel, before Read the sign) is not
news. In DRIVE only the zones in DRIVE_SPOKEN_ZONES are spoken (decision 052),
in its own words, "Entering" and "Exiting" (060),
in LANE_CENTRE only those in LANE_CENTRE_SPOKEN_ZONES, none (058);
Drive with Pauses speaks every zone, as the quiz does (057). A voted sign is spoken whenever it appears or changes.

What the robot does is spoken on each state change, from STATE_PHRASES: the
most specific key with a phrase, of TURN_LEFT / TURN_RIGHT (the turn's
direction), <state>_FROM_<last state> and <state>. So TURN says which way,
CROSS after STOP_HOLD says "Continuing" and plain CROSS "Going straight",
REACQUIRE after TURN "Turn complete", LANE_FOLLOW after REACQUIRE "Lane
reacquired" (not in DRIVE or DRIVE_PAUSED: DRIVE_SILENT_STATES, decisions
056, 057), and a state
with no phrase (LANE_FOLLOW at a run's start) is silent. RECOVERING is spoken as the recovery pivot starts, SEARCH_PIVOT as SEARCH's
hold ends without the lane (SEARCH again if the override restarts the hold),
and OVERRIDE_ON / OVERRIDE_OFF, in every mode, as the override is switched
(decision 059). SAFE_STOP speaks its
reason's STOP_REASON_PHRASES entry, else STATE_PHRASES' SAFE_STOP. These are
spoken in DRIVE, LANE_CENTRE and DRIVE_PAUSED only (DRIVE_MODES), except SAFE_STOP and
FINISHED (every mode). In LANE_CENTRE an offset is spoken too: Correcting left
/ right past OFF_CENTRE_M, then Centred within CENTRED_M (decision 053). update()
sees every packet (ui/screen.py), so no state change is missed.

Station 2 (decision 054): while Manual Course is selected and the robot is in
IDLE, one of the owner's F1 WAVs (F1_FILES; ui/f1_sounds.py times them) plays
at a random moment every
F1_INTERVAL_S, at F1_VOLUME, only when no phrase is playing or waiting; it is
cut when the mode changes.

One phrase at a time: USB_SoundController starts each sound at once on a free
channel, so two phrases asked for together would talk over each other. The
announcer queues them and starts the next once the last one's length plus
AUDIO_GAP_S has passed. What the robot does is never dropped and goes first;
of zones and signs at most one waits per kind (a newer zone replaces a zone
still waiting).
"""
import os
import subprocess
import wave
import zlib

from robot_types import DRIVE_MODES, RunMode, State
from ui.course import course_module
from ui.f1_sounds import F1Schedule

_HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # autonomous/
_RENDER_ERRORS = (OSError, subprocess.SubprocessError, wave.Error, EOFError)
_EVERY_MODE = ("SAFE_STOP", "FINISHED", "OVERRIDE_ON", "OVERRIDE_OFF")   # state phrases spoken outside DRIVE_MODES too
# SEARCH's phase within the state (decision 059): the hold starting again
# (the override switched on) and its end without the lane are spoken.
_SEARCH_PHASE_KEYS = {"hold": "SEARCH", "pivot": "SEARCH_PIVOT"}
_ACTION_KINDS = ("state", "stop")         # never dropped, played before zones and signs


class Announcer:
    def __init__(self, cfg, make_player=None, render=None, rng=None):
        self.cfg = cfg
        self.enabled = cfg.AUDIO_ENABLED
        self._make_player = make_player or _course_player
        self._render = render or render_phrase
        self.player = None
        self.clips = {}                  # (kind, member name) -> (path, seconds)
        self.pending = []                # (kind, member name), oldest first
        self.busy_until = 0.0
        self.last = {"zone": None, "sign": None}
        self.last_state, self.last_recovering = None, False
        self.last_search_phase, self.last_override = None, False
        self.f1 = {}                     # Station 2: F1_FILES name -> (path, seconds)
        self.f1_schedule = F1Schedule(cfg, (), rng)
        self._f1_on, self._f1_until = False, 0.0   # Manual Course in IDLE; the sound playing ends
        self.offset = None               # Lane Centering: +1 / -1 once Correcting was said, None when centred
        self._offset_t = None            # when the lateral first met the limit now waited for

    def prepare(self):
        # Renders missing WAVs, then opens the sound player. Any failure is
        # logged and leaves the announcer (or that phrase) silent.
        if not self.enabled:
            return
        folder = os.path.join(_HERE, self.cfg.AUDIO_DIR)
        os.makedirs(folder, exist_ok=True)
        for kind, phrases in (("sign", self.cfg.SIGN_PHRASES), ("zone", self.cfg.ZONE_PHRASES),
                              ("drive_zone", self.cfg.DRIVE_SPOKEN_ZONES),
                              ("state", self.cfg.STATE_PHRASES),
                              ("stop", self.cfg.STOP_REASON_PHRASES)):
            for name, text in phrases.items():
                clip = self._clip(folder, kind, name, text)
                if clip is not None:
                    self.clips[(kind, name)] = clip
        self._prepare_f1(os.path.join(folder, self.cfg.F1_DIR))
        try:
            self.player = self._make_player(self.cfg)
        except Exception as e:
            print(f"Announcer: no sound ({e}); display carries on silent")
            self.enabled = False

    def update(self, packet, now):
        # Called with every UiPacket in order (or None), and once per display
        # cycle: queues what changed, then starts the next phrase if free.
        if not self.enabled or self.player is None:
            return
        if packet is not None:
            location, vote = packet.location, packet.sign_vote
            in_pass = location is not None and location.dist_to_centre_m is not None
            only = {RunMode.DRIVE: self.cfg.DRIVE_SPOKEN_ZONES,
                    RunMode.LANE_CENTRE: self.cfg.LANE_CENTRE_SPOKEN_ZONES}.get(packet.mode)
            self._note("zone", location.zone if in_pass else None, speak_first=False, only=only,
                       clip_kind="drive_zone" if packet.mode == RunMode.DRIVE else None)
            self._note("sign", vote.sign if vote is not None else None, speak_first=True)
            self._note_action(packet)
            self._note_offset(packet)
            self._note_f1(packet, now)
        self._play_next(now)

    def close(self):
        if self.player is not None:
            self.player.stop_sound()
            self.player.close()
            self.player = None

    def _note(self, kind, value, speak_first, only=None, clip_kind=None):
        # A new zone or voted sign queues its phrase; None (no pass, vote
        # cleared) is silent but lets the same value be spoken again later.
        # speak_first False: a value right after None only sets the baseline.
        # only: the member names spoken (None: all); the rest are silent.
        # clip_kind: the clips to speak it with, if not kind's own (DRIVE's
        # zones, decision 060); it still waits as one of kind.
        previous = self.last[kind]
        if value == previous:
            return
        self.last[kind] = value
        if previous is None and not speak_first:
            return
        key = (clip_kind or kind, value.name) if value is not None else None
        if key in self.clips and (only is None or value.name in only):
            self.pending = [p for p in self.pending if p[0] not in (kind, key[0])] + [key]

    def _note_action(self, packet):
        # The override switched, then a state change (or the recovery pivot
        # starting, or SEARCH's hold ending or starting again) -> its phrase,
        # queued behind any action phrase still waiting, never replaced.
        state, last = packet.state, self.last_state
        keys = []
        if packet.override != self.last_override:
            keys.append(("state", "OVERRIDE_ON" if packet.override else "OVERRIDE_OFF"))
        if state != last:
            keys.append(self._state_key(packet, last))
        elif packet.recovering and not self.last_recovering:
            keys.append(("state", "RECOVERING"))
        elif state == State.SEARCH and packet.search_phase != self.last_search_phase:
            name = _SEARCH_PHASE_KEYS.get(packet.search_phase)
            keys.append(("state", name) if name else None)
        self.last_state, self.last_recovering = state, packet.recovering
        self.last_search_phase, self.last_override = packet.search_phase, packet.override
        for key in keys:
            if key is None or key not in self.clips:
                continue
            if packet.mode in (RunMode.DRIVE, RunMode.DRIVE_PAUSED) and key[1] in self.cfg.DRIVE_SILENT_STATES:
                continue
            if packet.mode in DRIVE_MODES or key[0] == "stop" or key[1] in _EVERY_MODE:
                self.pending.append(key)

    def _note_offset(self, packet):
        # Lane Centering (decision 053): Correcting left / right once the lane
        # lateral is past OFF_CENTRE_M for OFF_CENTRE_S (+ = right of the line:
        # it steers left), then Centred once within CENTRED_M for CENTRED_S.
        # Only in LANE_FOLLOW outside a pass and not pivoting back; anywhere
        # else it starts again, silent. A packet with no lateral changes nothing.
        cfg, loc, lane = self.cfg, packet.location, packet.lane
        if (packet.mode != RunMode.LANE_CENTRE or packet.state != State.LANE_FOLLOW
                or packet.recovering or (loc is not None and loc.dist_to_centre_m is not None)):
            self.offset, self._offset_t = None, None
            return
        x = lane.lateral_err_m if lane is not None else None
        if x is None:
            return
        if self.offset is None:
            met, hold = abs(x) > cfg.OFF_CENTRE_M, cfg.OFF_CENTRE_S
        else:
            met, hold = abs(x) < cfg.CENTRED_M, cfg.CENTRED_S
        if not met:
            self._offset_t = None
            return
        if self._offset_t is None:
            self._offset_t = packet.t
        if packet.t - self._offset_t < hold:
            return
        self._offset_t = None
        if self.offset is None:
            self.offset = 1 if x > 0 else -1
            key = ("state", "CORRECTING_LEFT" if x > 0 else "CORRECTING_RIGHT")
        else:
            self.offset, key = None, ("state", "CENTRED")
        if key in self.clips:
            self.pending.append(key)

    def _state_key(self, packet, last):
        # The most specific phrase for entering packet.state from last.
        state = packet.state
        if state == State.SAFE_STOP and ("stop", packet.stop_reason) in self.clips:
            return "stop", packet.stop_reason
        names = [state.name]
        if last is not None:
            names.insert(0, f"{state.name}_FROM_{last.name}")
        if state == State.TURN and packet.turn_direction:
            names.insert(0, "TURN_LEFT" if packet.turn_direction > 0 else "TURN_RIGHT")
        return next((("state", n) for n in names if ("state", n) in self.clips), None)

    def _play_next(self, now):
        # A waiting phrase first; else an F1 sound if one is due (Station 2).
        if now < self.busy_until:
            return
        if self.pending:
            first = next((i for i, p in enumerate(self.pending) if p[0] in _ACTION_KINDS), 0)
            path, seconds = self.clips[self.pending.pop(first)]
            self.player.play_audio(path)
        elif self._f1_on and self.f1_schedule.due(now):
            path, seconds = self.f1[self.f1_schedule.take(now)]
            self.player.set_volume(self.cfg.F1_VOLUME)     # queued: this sound only
            self.player.play_audio(path)
            self.player.set_volume(self.cfg.AUDIO_VOLUME)
            self._f1_until = now + seconds
        else:
            return
        self.busy_until = now + seconds + self.cfg.AUDIO_GAP_S

    def _prepare_f1(self, folder):
        # Station 2 (decisions 054, 055): each F1_FILES sound, the owner's
        # WAV in folder; one missing or unreadable is left out, with a message.
        for name, file_name in self.cfg.F1_FILES.items():
            path = os.path.join(folder, file_name)
            try:
                self.f1[name] = (path, wav_seconds(path))
            except _RENDER_ERRORS as e:
                print(f"Announcer: F1 sound {file_name} not played ({e}); put the WAV in {folder}")
        self.f1_schedule.names = list(self.f1)

    def _note_f1(self, packet, now):
        # F1 sounds while Manual Course is selected and the robot is in IDLE:
        # timed from when that starts; when it ends, a sound playing is cut.
        on = packet.mode == RunMode.MANUAL_COURSE and packet.state == State.IDLE
        if on == self._f1_on:
            return
        self._f1_on = on
        if on:
            self.f1_schedule.start(now)
            return
        self.f1_schedule.stop()
        if now < self._f1_until:
            self.player.stop_sound()
            self.player.set_volume(self.cfg.AUDIO_VOLUME)   # stop_sound drops the queued reset
            self.busy_until = self._f1_until = now

    def _clip(self, folder, kind, name, text):
        # (path, seconds) for one phrase, rendering it if missing; None on failure.
        name = name.replace(" ", "_")      # stop reasons are text
        path = os.path.join(folder, f"{kind}_{name}_{zlib.crc32(text.encode()):08x}.wav")
        try:
            if not os.path.exists(path):
                self._render(text, path, self.cfg)
            return path, wav_seconds(path)
        except _RENDER_ERRORS as e:
            print(f"Announcer: '{text}' not rendered ({e}); it will not be spoken")
            return None


def render_phrase(text, path, cfg):
    # text2wave -> path. Written to a temporary name first, so an interrupted
    # render never leaves a broken WAV that a later start-up would reuse.
    tmp = path + ".tmp"
    subprocess.run(["text2wave", "-scale", str(cfg.AUDIO_TTS_SCALE), "-o", tmp],
                   input=f"{text}\n", text=True, check=True, timeout=cfg.AUDIO_RENDER_TIMEOUT_S,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    os.replace(tmp, path)


def wav_seconds(path):
    with wave.open(path, "rb") as w:
        return w.getnframes() / w.getframerate()


def _course_player(cfg):
    return course_module("usb_sound_controller").USB_SoundController(volume=cfg.AUDIO_VOLUME)

"""Operator process: compose the screen, show it full screen, read taps, keys
and the PS5 controller, and speak zones and signs.

run_ui is the process entry point (started by ui.link.start_ui). Each cycle
it waits on the packet queue with get(timeout) until the next redraw (every
packet goes into the strip chart and keeps the last camera views), composes
the chosen view as one DISPLAY_SIZE BGR image, and shows it with pygame.

Layout (800 x 480): a main area (640 x 480) with the run-mode banner along
its top in every view (camera views are letterboxed under it, never
stretched; a red REC and the recording time while recording) and a 160 px
control column on the right in every view: START, REC (record and START;
again: STOP), STOP (not an e-stop), the warning light, OVERRIDE (a toggle,
decision 059) and VIEW.
Views cycle DRIVE (glanceable, default) -> CAMERA -> DIAGNOSTIC (every number).

The PS5 controller (ui/gamepad.py) is read from the same pygame events as the
taps; its triggers and left stick go to main every cycle (driving by hand
while stopped). The announcer (ui/announcer.py) is fed the newest packet
every cycle.

pygame is imported only inside this process, after the display environment
defaults are set, so the main process never loads it.
"""
import os
import queue
import signal
import time

import cv2
import numpy as np

from robot_types import State, UiCommand
from ui.announcer import Announcer
from ui.gamepad import Gamepad
from ui.overlay import (AMBER, BG, GREEN, LINE, MUTED, PANEL, RED, TEXT, draw_annotations,
                        draw_behaviour, draw_front_overlay, draw_no_data, draw_sign_overlay,
                        draw_sign_panel, mark_stale)
from ui.panels import (History, behaviour_lines, draw_status_banner, draw_chart, draw_header,
                       draw_lane_gauge, draw_preflight, draw_status, draw_steer_bar, finish_frame,
                       preflight, rec_time)
from ui.text import draw_text

VIEWS = ("drive", "camera", "diagnostic")
COLUMN_ZONES = ("start", "rec", "stop", "light", "override", "next")
COLUMN_SPLITS = (0.0, 0.205, 0.355, 0.555, 0.7, 0.85, 1.0)  # fractions of screen height
TAP_COMMANDS = {"start": UiCommand.START, "rec": UiCommand.RECORD, "stop": UiCommand.STOP,
                "override": UiCommand.OVERRIDE, "next": UiCommand.NEXT_VIEW}
REC_FILL = (30, 30, 150)                            # BGR; REC button while recording
INSET_FRAC = 0.33                                   # side-camera inset, fraction of main width
GAP = 16                                            # px; margin inside the main area
BANNER_H = 30                                       # px; run-mode banner along the top
SIGN_PANEL = (250, 112)                             # px; crop, label and scores in the camera view
MODE_KEYS = {"K_1": UiCommand.MODE_DRIVE, "K_2": UiCommand.MODE_INTERSECTION,
             "K_3": UiCommand.MODE_SIGNS, "K_4": UiCommand.MODE_MANUAL,
             "K_5": UiCommand.MODE_LANE, "K_6": UiCommand.MODE_DRIVE_PAUSED}            # pygame key name -> command


def make_layout(display_size):
    # {'main': rect, 'start' | 'rec' | 'stop' | 'light' | 'override' | 'next': rect}
    w, h = display_size
    main_w = min(w, h * 4 // 3)
    bounds = [int(round(f * h)) for f in COLUMN_SPLITS]
    layout = {"main": (0, 0, main_w, h)}
    for name, y0, y1 in zip(COLUMN_ZONES, bounds, bounds[1:]):
        layout[name] = (main_w, y0, w - main_w, y1 - y0)
    return layout


class Screen:
    def __init__(self, cfg, clock=time.monotonic):
        self.cfg = cfg
        self.clock = clock
        self.layout = make_layout(cfg.DISPLAY_SIZE)
        self.view = cfg.UI_START_VIEW
        self.history = History(cfg)
        self.packet = None               # newest packet
        self.front = None                # last FrontResult received (with view)
        self.side = None
        self.sign = None                 # last SignObs received (signs are read at SIGN_HZ)
        self.quit = False

    def update(self, packet):
        # Called for every packet drained from the queue.
        self.packet = packet
        self.history.add(packet)
        if packet.front is not None:
            self.front = packet.front
            if packet.front.sign is not None:
                self.sign = packet.front.sign
        if packet.side is not None:
            self.side = packet.side

    def next_view(self):
        self.view = VIEWS[(VIEWS.index(self.view) + 1) % len(VIEWS)]

    def draw(self, packet, view):
        # Compose the chosen view at DISPLAY_SIZE; returns the BGR image.
        w, h = self.cfg.DISPLAY_SIZE
        frame = np.empty((h, w, 3), np.uint8)
        frame[:] = BG
        x, y, mw, mh = self.layout["main"]
        draw_status_banner(frame, (x, y, mw, BANNER_H), packet, self.cfg)
        main = _sub(frame, (x, y + BANNER_H, mw, mh - BANNER_H))
        if packet is None:
            draw_no_data(main, "robot link")
        else:
            {"drive": self._draw_drive_view, "camera": self._draw_camera_view,
             "diagnostic": self._draw_diagnostic_view}[view](main, packet)
        self._draw_column(frame, packet, view)
        return frame

    def handle_input(self, events):
        # Taps and keys -> the first UiCommand, or None. q / window close
        # set self.quit (display only; the robot keeps running).
        import pygame
        command = None
        for event in events:
            found = None
            if event.type == pygame.QUIT:
                self.quit = True
            elif event.type == pygame.KEYDOWN:
                found = self._key_command(event.key, pygame)
            elif event.type == pygame.MOUSEBUTTONDOWN:
                found = self._tap_command(event.pos)
            command = command or found
        return command

    # ---------------------------------------------------------------- views

    def _draw_drive_view(self, main, packet):
        # Header; then pre-flight (IDLE) or lane gauge and steering bar;
        # the tuning chart along the bottom.
        h, w = main.shape[:2]
        inner = w - 2 * GAP
        draw_header(main, (0, 0, w, 96), packet)
        if packet.state == State.IDLE:
            draw_preflight(main, (GAP, 104, inner, 190), preflight(packet, self.cfg))
        else:
            draw_lane_gauge(main, (GAP, 104, inner, 96), packet.lane, self.cfg)
            draw_steer_bar(main, (GAP, 240, inner, 28), packet.drive.steer, self.cfg)
        draw_chart(main, (GAP, 300, inner, h - 300 - GAP), self.history, self.cfg)

    def _draw_camera_view(self, main, packet):
        # Front camera at 4:3, centred in the main area, with what the robot
        # is doing (top-left), the sign box, label, crop and scores; side
        # camera as an inset.
        h, w = main.shape[:2]
        cw = min(w, h * 4 // 3)
        cx0 = (w - cw) // 2
        main[:, cx0:cx0 + cw] = self._camera_image("front", (cw, h), packet)
        pw, ph = SIGN_PANEL
        draw_sign_panel(main, (cx0 + cw - pw - GAP, h - ph - 2 * GAP, pw, ph),
                        self.front.view if self.front is not None else None,
                        self._fresh_sign(), packet.sign_vote, self.cfg)
        ih = int(w * INSET_FRAC) * 3 // 4
        iw = ih * 4 // 3
        if self.side is not None:                  # the upright side view is taller than wide
            iw = ih * self.side.view.shape[1] // self.side.view.shape[0]
        x0 = w - iw - GAP
        main[GAP:GAP + ih, x0:x0 + iw] = self._camera_image("side", (iw, ih))
        cv2.rectangle(main, (x0 - 1, GAP - 1), (x0 + iw, GAP + ih), LINE, 1)

    def _draw_diagnostic_view(self, main, packet):
        draw_status(main, packet, self.cfg)

    def _fresh_sign(self):
        # The last sign reading, or None once it is older than UI_VIEW_STALE_S
        # (sign reading switched off, or the camera stopped).
        if self.sign is None or self.clock() - self.sign.t > self.cfg.UI_VIEW_STALE_S:
            return None
        return self.sign

    def _camera_image(self, kind, size, packet=None):
        # The kept view enlarged to size, then annotated at that size; STALE
        # when old, NO DATA if nothing has ever arrived.
        result = self.front if kind == "front" else self.side
        img = np.zeros((size[1], size[0], 3), np.uint8)
        if result is None:
            draw_no_data(img, f"{kind} camera")
            return img
        img[:] = cv2.resize(result.view, size, interpolation=cv2.INTER_LINEAR)
        scale = size[0] / result.view.shape[1]
        if kind == "front":
            if packet is not None:                   # first: the vision overlays go over it
                draw_behaviour(img, self._behaviour_lines(packet), scale,
                               finish_frame(packet.state, packet.finish_phase))
            draw_front_overlay(img, result, scale)
            if result.location is not None:          # crossing line, flare, dashes
                draw_annotations(img, result.location.annotations, scale)
            draw_sign_overlay(img, self._fresh_sign(),
                              packet.sign_vote if packet is not None else None, self.cfg, scale)
        else:
            draw_annotations(img, result.annotations, scale)     # surface box and class
        age = self.clock() - result.t
        if age > self.cfg.UI_VIEW_STALE_S:
            mark_stale(img, age)
        return img

    def _behaviour_lines(self, packet):
        loc = packet.location
        in_pass = loc is not None and loc.dist_to_centre_m is not None
        return behaviour_lines(packet.state, packet.t, self.cfg, packet.state_t,
                               packet.turn_direction, packet.turn_phase, packet.recovering,
                               packet.finish_phase, packet.stop_reason,
                               loc.zone if in_pass else None,
                               -loc.dist_to_centre_m if in_pass else None, packet.search_phase)

    # ---------------------------------------------------------------- control column

    def _draw_column(self, frame, packet, view):
        ready = packet is not None and all(ok for _, ok in preflight(packet, self.cfg))
        _button(frame, self.layout["start"], (40, 95, 36) if ready else PANEL, "START",
                "ready" if ready else "not ready", GREEN if not ready else TEXT)
        rec = packet.recording if packet is not None else None
        if rec is None:
            _button(frame, self.layout["rec"], PANEL, "REC", "record + start", RED, size=26)
        else:
            _button(frame, self.layout["rec"], REC_FILL, "STOP REC", rec_time(rec, packet.t),
                    TEXT, size=22)
        _button(frame, self.layout["stop"], (40, 40, 170), "STOP", "not an e-stop", TEXT)
        self._draw_light(frame, packet)
        on = packet is not None and packet.override
        _button(frame, self.layout["override"], AMBER if on else PANEL, "OVERRIDE ON" if on else "OVERRIDE",
                "" if on else "off", BG if on else AMBER, size=20)
        _button(frame, self.layout["next"], PANEL, "VIEW", view.upper(), TEXT, size=22)

    def _draw_light(self, frame, packet):
        # One glanceable health light: ALL OK, or the warning count and the first one.
        x, y, w, h = self.layout["light"]
        if packet is None:
            return
        n = len(packet.warnings)
        colour = RED if n else GREEN
        cv2.circle(frame, (x + 22, y + 30), 9, colour, -1, cv2.LINE_AA)
        draw_text(frame, f"{n} WARN" if n else "ALL OK", (x + 40, y + 38), 22, colour, bold=True)
        if n:
            draw_text(frame, packet.warnings[0].name.replace("_", " ").lower(),
                      (x + 12, y + 66), 14, MUTED)

    # ---------------------------------------------------------------- input

    def _key_command(self, key, pygame):
        if key == pygame.K_SPACE:
            return UiCommand.START             # as PS5 Cross; obeyed in IDLE and SAFE_STOP
        if key == pygame.K_s:
            return UiCommand.STOP              # as PS5 R1 and s + Enter in the terminal
        if key == pygame.K_v:
            return UiCommand.NEXT_VIEW
        if key == pygame.K_r:
            return UiCommand.RECORD
        if key == pygame.K_o:
            return UiCommand.OVERRIDE          # as PS5 Circle (decision 059)
        for name, command in MODE_KEYS.items():
            if key == getattr(pygame, name):
                return command
        if key == pygame.K_q:
            self.quit = True
        return None

    def _tap_command(self, pos):
        px, py = pos
        for zone, command in TAP_COMMANDS.items():
            x, y, w, h = self.layout[zone]
            if x <= px < x + w and y <= py < y + h:
                return command
        return None


# ---------------------------------------------------------------- drawing helpers

def _sub(frame, rect):
    x, y, w, h = rect
    return frame[y:y + h, x:x + w]


def _button(frame, rect, fill, title, subtitle, title_colour, size=34):
    x, y, w, h = rect
    cv2.rectangle(frame, (x + 6, y + 6), (x + w - 7, y + h - 7), fill, -1, cv2.LINE_AA)
    cx, cy = x + w // 2, y + h // 2
    draw_text(frame, title, (cx, cy + size // 3), size, title_colour, bold=True, align="centre")
    draw_text(frame, subtitle, (cx, cy + size // 3 + 24), 15, AMBER if subtitle == "not ready"
              else MUTED, align="centre")


# ---------------------------------------------------------------- process

def run_ui(packet_q, cmd_q, cfg=None):
    # Operator process loop: newest packet -> Screen.draw -> taps, keys and
    # PS5 buttons -> announcer -> wait for UI_HZ. cfg is None when started as
    # a process: it imports config itself.
    signal.signal(signal.SIGINT, signal.SIG_IGN)    # Ctrl-C is main's; main stops us
    if cfg is None:
        import config as cfg
    _set_display_env()
    display = open_display(cfg)
    if display is None:
        return
    pygame, surface = display
    screen, parent = Screen(cfg), os.getppid()
    signal.signal(signal.SIGTERM, lambda *_: setattr(screen, "quit", True))   # stop_ui
    show(pygame, surface, screen.draw(None, screen.view))  # on screen while phrases render
    gamepad, announcer = Gamepad(cfg), Announcer(cfg)
    try:
        announcer.prepare()
        period, next_t = 1.0 / cfg.UI_HZ, time.monotonic()
        while not screen.quit and os.getppid() == parent:
            next_t += period
            _drain(packet_q, screen, next_t, announcer)
            show(pygame, surface, screen.draw(screen.packet, screen.view))
            _read_input(pygame.event.get(), screen, gamepad, cmd_q)
            announcer.update(None, time.monotonic())     # packets were noted in _drain
            next_t = max(next_t, time.monotonic())
    finally:
        announcer.close()
        pygame.quit()


def _set_display_env():
    # Launched over SSH: point SDL at the desktop session. Defaults only;
    # values already set are never overwritten.
    os.environ.setdefault("WAYLAND_DISPLAY", "wayland-0")
    os.environ.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
    os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")


def open_display(cfg):
    # Full screen at DISPLAY_SIZE -> (pygame, surface), or None (logged).
    try:
        import pygame
        pygame.display.init()
        info = pygame.display.Info()
        actual, wanted = (info.current_w, info.current_h), tuple(cfg.DISPLAY_SIZE)
        if actual != wanted:
            print(f"UI warning: screen reports {actual[0]}x{actual[1]}, "
                  f"DISPLAY_SIZE is {wanted[0]}x{wanted[1]}")
        surface = pygame.display.set_mode(wanted, pygame.FULLSCREEN)
        pygame.mouse.set_visible(False)
        return pygame, surface
    except Exception as e:
        print(f"UI: display did not open ({e}); display process exiting, robot keeps running")
        return None


def show(pygame, surface, frame):
    rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
    surface.blit(pygame.image.frombuffer(rgb.tobytes(), rgb.shape[1::-1], "RGB"), (0, 0))
    pygame.display.flip()


def _drain(packet_q, screen, until, announcer=None):
    # Blocks in packet_q.get(timeout) (no busy wait), feeding every packet to
    # the screen and the announcer (so it sees every state change) until the
    # next redraw time.
    while True:
        remaining = until - time.monotonic()
        try:
            packet = packet_q.get(timeout=remaining) if remaining > 0 else packet_q.get_nowait()
        except (queue.Empty, EOFError, OSError):
            return
        screen.update(packet)
        if announcer is not None:
            announcer.update(packet, time.monotonic())
        if remaining <= 0:
            return


def _read_input(events, screen, gamepad, cmd_q):
    # Taps and keys, then PS5 buttons, all from this cycle's events; then the
    # PS5 triggers and stick (main drives by hand with them only when stopped).
    for command in [screen.handle_input(events)] + gamepad.poll(events):
        _route(command, screen, cmd_q)
    if gamepad.manual_input is not None:
        try:
            cmd_q.put_nowait(gamepad.manual_input)
        except queue.Full:
            pass


def _route(command, screen, cmd_q):
    # NEXT_VIEW stays here; START, STOP and the mode commands go to main
    # (dropped if its queue is full).
    if command == UiCommand.NEXT_VIEW:
        screen.next_view()
    elif command is not None:
        try:
            cmd_q.put_nowait(command)
        except queue.Full:
            pass

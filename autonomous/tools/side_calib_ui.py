"""Guided side camera ground calibration on the robot's 7" touch display.

The same screens as the front's board session (tools/calib_ui.py), for the
side camera (turn step 6; docs/DESIGN.md, Side camera calibration): the
board photographed at each CALIB_SIDE_POSITIONS spot beside the robot, one
homography fitted, APPLY writes SIDE_GROUND_H. The maths is in
tools/calibrate.py (fit_side_session); this file guides.

Stop main.py first (it owns the side camera), then from the autonomous/ folder:

    python -m tools.side_calib_ui                # side board session, about 10 minutes
    python -m tools.side_calib_ui --resume calibration/side_20261209_140000

What you need: the robot on a straight on the course mat, square to the road;
the rear-axle line marked on the mat out to the right with a tape measure
laid along it (0 under the centreline); the printed chessboard. Each board is
measured as for the front: the tape reading at its nearest row of inner
corners, and how far its centre sits ahead or behind the tape.

    WELCOME   setup checklist; set the measured square size
    PLACE     live side view (upright) beside a top-down map of the spot;
              CAPTURE when the board is found
    CONFIRM   enter where the board really is; KEEP or RETAKE
    RESULTS   per-board error with hints, the check photo verdict; APPLY

Photos and positions are saved as you go (calibration/side_<time>/), so a
quit or crash loses nothing: --resume carries on, or refits a finished session.
"""
import argparse
import os
import sys

import cv2

# Let `python tools/<file>.py` find modules in autonomous/.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from robot_types import LatestValue  # noqa: E402
from tools import calibrate  # noqa: E402
from tools.calib_ui import (MAIN_W, SQUARE_STEPS, TAG, BoardView, CalibApp,  # noqa: E402
                            LiveBoard, _draw_outline, run)
from tools.guide_draw import (Button, draw_adjuster, draw_banner, draw_paragraph,  # noqa: E402
                              draw_steps, say)
from ui.overlay import AMBER, GREEN, LINE, MUTED, PANEL, PURPLE, TEXT, YELLOW  # noqa: E402
from ui.text import draw_text  # noqa: E402

LIVE_W = 360                             # px; the upright 240 x 320 view, scaled 1.5
PLAN_MARGIN_M = 0.04                     # m of mat shown around the spots on the map
ROBOT_OUT_M = 0.10                       # m; the map's robot block (a sketch, not a measurement)

SIDE_TIPS = {
    "welcome": "Side board session. Keep the robot and side camera still from now until APPLY: "
               "if either moves, the photos no longer agree. Measure one printed square with a "
               "ruler (printers rescale) and set it on the screen.",
    "place": "As for the front camera, with the tape running out to the right. Board long side "
             "along the robot, square to the tape. Put its NEAREST row of inner corners (where "
             "four squares meet, the row closest to the robot) on the tape reading shown, and its "
             "centre the distance shown ahead or behind the tape. Flat, no glare, the whole board "
             "in view and clear of the robot's block at the bottom of the view: slide it if "
             "needed and enter where it really is.",
    "confirm": "Read the tape at the nearest row of inner corners, and how far the board's centre "
               "sits ahead or behind the tape. A few mm matter: these numbers ARE the "
               "calibration.",
    "check_photo": "This is the CHECK photo: it is left out of the fit and used to verify it.",
    "results": "Each board is scored against a fit made without it, so a mis-measured spot "
               "stands out with the direction it seems off. Tap a row, then RETAKE to redo it.",
    "applied": "Saved SIDE_GROUND_H: the side camera's pixels to metres from the rear axle. If "
               "the side camera is moved or re-aimed, run this session again.",
}


class SideLiveBoard(LiveBoard):
    """The side webcam in its own thread at SIDE_CAPTURE_SIZE (not shrunk:
    far boards are only found at this size), each frame turned upright and
    searched for the board at half size: the full search (the fast one misses
    far boards) takes about 0.4 s a frame at full size with no board, 0.12 s
    at half. CAPTURE searches the full-size frame."""

    def __init__(self, cfg, source=None):
        from hal.camera import CameraStream, UsbSource
        self.cfg = cfg
        self.slot = LatestValue()
        source = source or UsbSource(cfg.SIDE_CAM_DEVICE, cfg.SIDE_CAPTURE_SIZE,
                                     cfg.SIDE_CAM_FOURCC, cfg, cfg.SIDE_CAPTURE_SIZE)
        self.stream = CameraStream(source, self._detect, self.slot, "side", cfg)

    def _detect(self, frame):
        from perception.side_surface import upright
        image = upright(frame.image, self.cfg)
        half = cv2.resize(image, (image.shape[1] // 2, image.shape[0] // 2),
                          interpolation=cv2.INTER_AREA)
        corners = calibrate.find_board_corners(half, self.cfg.CALIB_PATTERN)
        return BoardView(image, None if corners is None else corners * 2 + 0.5, frame.t)


class SideCalibApp(CalibApp):
    """CalibApp's board session for the side camera."""

    MODULE = "tools.side_calib_ui"
    TIPS = SIDE_TIPS
    CONFIRM_TEXT = ("Read the tape at the nearest row of inner corners, and how far the board's "
                    "centre is ahead or behind the tape.",
                    "CHECK photo: left out of the fit, used to verify it.")
    ENTRY_LABELS = ("Nearest corner row (tape reading)", "Board centre, ahead (+) of the tape")
    PREVIEW_BUTTON = ("VIEW", "forward lines")
    PREVIEW_BANNER = "Corners (red); forward every 5 cm, the rear axle in yellow"

    # ---------------------------------------------------------------- hooks

    def positions(self):
        return self.cfg.CALIB_SIDE_POSITIONS

    def _spot_text(self, near, lat):
        return f"nearest corner row at {near * 100:.1f} cm on the tape, centre {_ahead(lat)}"

    def _fit(self):
        return calibrate.fit_side_session(self.folder, self.cfg)

    def _report_lines(self):
        return calibrate.side_report_lines(self.result, self.cfg)

    def _extra_lines(self):
        return []

    def _board_note(self, board):
        return calibrate.board_note(board, self.cfg, calibrate.SIDE_WORDS)

    def _apply_result(self):
        return self._apply(calibrate.side_config_values(self.result))

    # ---------------------------------------------------------------- WELCOME

    def _draw_welcome(self, img):
        draw_text(img, "Side camera calibration", (20, 44), 30, TEXT, bold=True)
        y = draw_steps(img, [
            "Robot on a straight on the mat, square to the road. Keep it and the side camera "
            "still until APPLY.",
            "Mark the rear-axle line on the mat out to the right. Lay a tape measure along it, "
            "0 under the robot's centreline: the front's tape, turned to the right.",
            f"You will place the board at {len(self.positions())} spots beside the robot, as for "
            "the front: long side along the robot, square to the tape, its nearest row of inner "
            "corners on the tape reading shown, its centre ahead or behind the tape as shown. "
            "The map shows each spot.",
            "Measure one printed square with a ruler and set it below.",
        ], (20, 84), MAIN_W - 40, 17)
        self.zones += draw_adjuster(img, (20, max(y, 330), MAIN_W - 40, 76),
                                    "Printed square size", f"{self.square_m * 1000:.1f} mm",
                                    "square", SQUARE_STEPS)

    def _buttons_welcome(self):
        return [Button("start", "START", "board session", primary=True), None, None,
                Button("quit", "QUIT")]

    def _on_welcome(self, name):
        if name.startswith("square:"):
            self.square_m = max(0.005, round(self.square_m + float(name[7:]), 4))
        elif name == "start":
            view = self.camera.latest()
            if view is None:
                self._flash("Waiting for the side camera")
                return
            self.folder = calibrate.new_session_dir(self.cfg, "side")
            calibrate.write_session_meta(self.folder, self.cfg, self.square_m,
                                         frame_size=(view.image.shape[1], view.image.shape[0]))
            say(TAG, f"Session folder: {self.folder}")
            self.spot = 0
            self.go("place")
        elif name == "quit":
            self.quit()

    # ---------------------------------------------------------------- PLACE

    def _draw_place(self, img):
        near, lat, role = self.positions()[self.spot]
        view = self.camera.latest()
        live = img[:, :LIVE_W]
        found = self._draw_live(live, view)
        expected = calibrate.side_expected_corners(self.cfg, near, lat)
        if expected is not None and view is not None:
            scale, offset = self.live_fit            # photo px -> screen
            to_photo = view.image.shape[1] / calibrate.side_view_size(self.cfg)[0]
            _draw_outline(live, expected * to_photo * scale + offset, self.cfg.CALIB_PATTERN, 1.0,
                          PURPLE)
        done = {i for i in range(len(self.positions())) if self._row_for_spot(i) is not None}
        draw_plan(img, (LIVE_W + 8, 44, MAIN_W - LIVE_W - 16, img.shape[0] - 92),
                  self.positions(), self.spot, done, self.square_m)
        kept = sum(r["role"] == "fit" for r in self.rows)
        draw_banner(img, f"Spot {self.spot + 1}/{len(self.positions())}  {role.upper()}:  near row "
                         f"{near * 100:.1f} cm,  centre {_ahead(lat)}", size=17)
        draw_banner(img, self._live_status(view, found, f"{kept} fit photos kept"),
                    GREEN if found else AMBER, top=False, size=16)

    # ---------------------------------------------------------------- APPLIED

    def _draw_applied(self, img):
        draw_text(img, "Saved to config.py", (20, 50), 30, GREEN, bold=True)
        check = self.result.get("check")
        lines = [f"SIDE_GROUND_H written; the old file is kept as "
                 f"{os.path.basename(self.applied_backup)}."]
        if check is None:
            lines.append("No check photo: the fit is not verified.")
        else:
            lines.append(f"Check photo: {check['rms_m'] * 1000:.1f} mm average "
                         f"({'PASS' if check['passed'] else 'FAIL'}, limit "
                         f"{check['tol_m'] * 1000:.0f} mm).")
        lines.append("If the side camera is moved or re-aimed, run this session again.")
        y = 96
        for line in lines:
            y = draw_paragraph(img, line, (20, y), MAIN_W - 40, 18) + 10


# ---------------------------------------------------------------- the map

def draw_plan(img, rect, spots, current, done, square_m):
    # Top-down map of the robot's right side (ahead up, out to the right),
    # zoomed to the spots: the tape along the axle mark with its readings,
    # and every spot's board (current amber, done green, others grey), long
    # side along the robot, its nearest inner row drawn thick. The robot
    # block (a sketch) shows if it is in range.
    x0, y0, w, h = rect
    cv2.rectangle(img, (x0, y0), (x0 + w, y0 + h), PANEL, -1)
    fwd_lo = min(s[1] for s in spots) - 3 * square_m - PLAN_MARGIN_M
    fwd_hi = max(s[1] for s in spots) + 3 * square_m + PLAN_MARGIN_M
    lat_lo = max(-PLAN_MARGIN_M, min(s[0] for s in spots) - square_m - PLAN_MARGIN_M)
    lat_hi = max(s[0] for s in spots) + 4 * square_m + PLAN_MARGIN_M
    scale = min(w / (lat_hi - lat_lo), h / (fwd_hi - fwd_lo))
    top = y0 + (h - (fwd_hi - fwd_lo) * scale) / 2

    def px(forward, lateral):
        return (int(round(x0 + (lateral - lat_lo) * scale)),
                int(round(top + (fwd_hi - forward) * scale)))

    if lat_lo < ROBOT_OUT_M:
        cv2.rectangle(img, px(fwd_hi, lat_lo), px(fwd_lo, ROBOT_OUT_M), LINE, -1)
    draw_text(img, "< robot", (x0 + 4, px(fwd_hi, 0)[1] + 16), 13, MUTED)
    cv2.line(img, px(0.0, max(lat_lo, 0.0)), px(0.0, lat_hi), YELLOW, 2)
    for cm in range(10, int(lat_hi * 100) + 1, 10):
        if cm / 100.0 > lat_lo:
            x, y = px(0.0, cm / 100.0)
            cv2.line(img, (x, y - 4), (x, y + 4), YELLOW, 1)
            draw_text(img, str(cm), (x, y + 16), 12, YELLOW, align="centre")
    draw_text(img, "yellow: the tape on the axle mark, cm", (x0 + 4, y0 + h - 8), 12, YELLOW)
    draw_text(img, "ahead ^", (x0 + w - 4, y0 + 16), 13, MUTED, align="right")
    order = [i for i in range(len(spots)) if i != current] + [current]
    for i in order:
        _draw_spot(img, px, spots[i], square_m, i, i == current, i in done)


def _draw_spot(img, px, spot, square_m, i, current, done):
    # One board on the map (long side along the robot): printed edge, the
    # nearest inner row, its number in the outer front corner.
    near, ahead, role = spot
    colour = AMBER if current else GREEN if done else LINE
    top_left = px(ahead + 3 * square_m, near - square_m)
    bottom_right = px(ahead - 3 * square_m, near + 4 * square_m)
    cv2.rectangle(img, top_left, bottom_right, colour, 2 if current else 1, cv2.LINE_AA)
    cv2.line(img, px(ahead - 2 * square_m, near), px(ahead + 2 * square_m, near), colour, 2)
    centre = px(ahead + 2.2 * square_m, near + 2.8 * square_m)
    label = f"{i + 1}" + (" chk" if role == "check" else "")
    draw_text(img, label, (centre[0], centre[1] + 5), 14 if current else 12,
              colour if current or done else MUTED, bold=current, align="centre")


def _ahead(ahead_m):
    # "on the tape", "8.0 cm ahead", "8.0 cm behind".
    if abs(ahead_m) < 0.0005:
        return "on the tape"
    return f"{abs(ahead_m) * 100:.1f} cm {'ahead' if ahead_m > 0 else 'behind'}"


# ---------------------------------------------------------------- command line

def parse_args(argv=None):
    p = argparse.ArgumentParser(description="Guided side camera calibration on the display.")
    p.add_argument("--resume", metavar="FOLDER", help="carry on (or refit) a side board session")
    return p.parse_args(argv)


def main(argv=None):
    args = parse_args(argv)
    say(TAG, "Starting the side camera (stop main.py first: only one program can use it).")
    camera = SideLiveBoard(config)
    try:
        camera.start()
    except Exception as e:
        raise SystemExit(f"[{TAG}] The side camera did not open ({e}). Is main.py or another "
                         "camera program still running?")
    try:
        app = SideCalibApp(config, camera, folder=args.resume)
        if not run(app, config):
            say(TAG, "No display. Without a screen: python -m tools.calibrate side capture N, "
                     "then python -m tools.calibrate side fit <folder>")
    finally:
        camera.stop()


if __name__ == "__main__":
    main()

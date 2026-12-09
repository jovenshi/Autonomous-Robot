"""Tests for tools/side_calib_ui.py: the side board session, driven by button
names with a fake camera showing the virtual side camera's boards
(test_calibrate.py). No camera, no display.

Run from the autonomous/ folder:  python -m pytest test/test_side_calib_ui.py
"""
import os
import sys
import types

import cv2
import numpy as np
import pytest

# Let `python test/<file>.py` find modules in autonomous/.
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

from test_calib_ui import FakeCamera, drawn, finish_fit  # noqa: E402
from test_calibrate import SIDE_SPOTS, side_board_image, side_cfg  # noqa: E402
from tools import calibrate, config_writer, side_calib_ui  # noqa: E402


@pytest.fixture
def cfg(tmp_path, monkeypatch):
    target = tmp_path / "config.py"
    target.write_text(open(config_writer.config_path()).read())
    monkeypatch.setattr(config_writer, "config_path", lambda: str(target))
    return side_cfg(DISPLAY_SIZE=(800, 480), CALIB_DIR=str(tmp_path / "calibration"),
                    CALIB_MIN_FIT_BOARDS=4, SIDE_GROUND_H=None)


def started(cfg, cam):
    app = side_calib_ui.SideCalibApp(cfg, cam)
    cam.show(side_board_image(*SIDE_SPOTS[0][:2]))
    app.press("start")
    return app


def place_every_spot(app, cam, spots=SIDE_SPOTS, entered=None):
    for i, (near, lat, role) in enumerate(spots):
        assert app.page == "place"
        cam.show(side_board_image(near, lat))
        drawn(app)
        app.press("capture")
        assert app.page == "confirm" and app.entry == [near, lat]
        if entered and i in entered:
            app.entry = list(entered[i])
        drawn(app)
        app.press("keep")


def test_side_session_then_apply(cfg, capsys):
    cam = FakeCamera(cfg)
    app = side_calib_ui.SideCalibApp(cfg, cam)
    assert app.page == "welcome"
    drawn(app)
    app.press("start")                                # no frame yet: stays
    assert app.page == "welcome" and app.folder is None
    cam.show(side_board_image(*SIDE_SPOTS[0][:2]))
    app.key("enter")
    assert app.page == "place" and os.path.basename(app.folder).startswith("side_")
    meta, _ = calibrate.read_session(app.folder)
    assert meta["frame_size"] == [240, 320]
    place_every_spot(app, cam)
    finish_fit(app)
    assert app.result["check"]["passed"] and app.selected is None
    app.press("preview")
    drawn(app)
    app.key("escape")
    app.press("apply")
    assert app.page == "applied" and np.array(cfg.SIDE_GROUND_H).shape == (3, 3)
    drawn(app)
    app.press("done")
    assert app.done
    out = " ".join(capsys.readouterr().out.split())     # say() wraps lines
    assert "Spot 1 of 6 (fit): nearest corner row at 26.0 cm on the tape, centre on the tape" in out
    assert "Spot 2 of 6 (fit): nearest corner row at 26.0 cm on the tape, centre 8.0 cm ahead" in out
    assert "CHECK photo" in out and "Wrote SIDE_GROUND_H" in out

    again = side_calib_ui.SideCalibApp(cfg, cam)      # with SIDE_GROUND_H: the purple outline
    again.folder = app.folder
    again.go("place")
    drawn(again)
    assert again.live_fit == (1.5, (0, 0))


def test_side_misplaced_board_is_flagged_and_retaken(cfg):
    cam = FakeCamera(cfg)
    app = started(cfg, cam)
    # Board 2 entered 8 mm behind where it lies. With five fit boards its neighbours' scores
    # (fitted with it) suffer too, but it is the worst and says which way.
    place_every_spot(app, cam, entered={1: (0.26, 0.072)})
    finish_fit(app)
    worst = max(app.result["boards"], key=lambda b: b["rms_m"])
    assert worst["name"] == "board_02.png"
    level, note = app._board_note(worst)
    assert level == "warn" and "further ahead" in note
    app.press("row:board_02.png")
    app.press("retake")
    assert app.page == "place" and app.spot == 1
    cam.show(side_board_image(0.26, 0.08))
    app.press("capture")
    assert app.entry == [0.26, 0.072]                 # starts from what was entered
    for _ in range(8):
        app.key("right")                              # the centre, ahead
    app.press("keep")
    finish_fit(app)
    assert all(app._board_note(b)[0] == "ok" for b in app.result["boards"])


def test_side_resume_goes_to_the_next_spot(cfg, capsys):
    cam = FakeCamera(cfg)
    app = started(cfg, cam)
    place_every_spot(app, cam, SIDE_SPOTS[:2])
    app.press("quit")
    assert "tools.side_calib_ui --resume" in capsys.readouterr().out
    again = side_calib_ui.SideCalibApp(cfg, cam, folder=app.folder)
    assert again.page == "place" and again.spot == 2
    place_every_spot(again, cam, SIDE_SPOTS[2:])
    finish_fit(again)


def test_live_board_turns_full_size_frames_upright(cfg):
    upright = side_board_image(*SIDE_SPOTS[1][:2], scale=3.2)
    raw = cv2.rotate(upright, cv2.ROTATE_90_CLOCKWISE)  # as the webcam, mounted on its side, gives it
    live = side_calib_ui.SideLiveBoard.__new__(side_calib_ui.SideLiveBoard)
    live.cfg = cfg
    view = live._detect(types.SimpleNamespace(image=raw, t=1.0))
    assert view.image.shape == (1024, 768, 3) and np.array_equal(view.image, upright)
    full = calibrate.find_board_corners(upright, cfg.CALIB_PATTERN)  # what CAPTURE finds
    assert np.abs(view.corners - full).max() < 2.0    # px; the half-size search, scaled back


def test_full_size_session_draws_the_outline_in_photo_px(cfg):
    cam = FakeCamera(cfg)
    app = side_calib_ui.SideCalibApp(cfg, cam)
    cam.show(side_board_image(*SIDE_SPOTS[0][:2], scale=3.2))
    app.press("start")
    assert calibrate.read_session(app.folder)[0]["frame_size"] == [768, 1024]
    for near, ahead, _ in SIDE_SPOTS:
        cam.show(side_board_image(near, ahead, scale=3.2))
        app.press("capture")
        app.press("keep")
    finish_fit(app)
    assert app.result["check"]["passed"]
    app.press("apply")
    app.go("place")
    drawn(app)
    assert app.live_fit[0] == pytest.approx(480 / 1024)


if __name__ == "__main__":
    sys.exit(pytest.main([__file__, "-v"]))

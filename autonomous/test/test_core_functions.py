"""Direct tests for core functions that were covered only through their
callers (BUILD_STATUS row 16). No camera or robot needed.

Run from the autonomous/ folder:  python -m pytest test
"""
import os
import sys
import threading

import cv2
import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from behavior.state_machine import Behaviour  # noqa: E402
from estimation.health import fps_min  # noqa: E402
from estimation.road_yaw import off_road_deg  # noqa: E402
from perception.color import mask_dark_lines, mask_dash, roi_brightness  # noqa: E402
from perception.front_lane import band_to_ground, fit_rms  # noqa: E402
from perception.signs import make_hog  # noqa: E402
from robot_types import ImuSample, RoadYaw  # noqa: E402
from ui.overlay import draw_sign_overlay, draw_sign_panel  # noqa: E402


def imu(yaw, valid=True):
    return ImuSample(yaw, 0.0, valid, 3, 0.0, 0.0)


def test_off_road_deg_is_road_minus_heading_and_none_without_both():
    road = RoadYaw(yaw_deg=10.0, t_anchor=0.0, valid=True)
    assert off_road_deg(imu(4.0), road) == pytest.approx(6.0)        # turn 6 deg left
    assert off_road_deg(imu(15.0), road) == pytest.approx(-5.0)
    assert off_road_deg(None, road) is None
    assert off_road_deg(imu(4.0, valid=False), road) is None
    assert off_road_deg(imu(4.0), None) is None
    assert off_road_deg(imu(4.0), RoadYaw(10.0, 0.0, False)) is None


def test_hand_driving_stops_drift_measuring_while_still():
    drift = threading.Event()
    beh = Behaviour(config, threading.Event(), threading.Event(), drift)
    beh.set_hand_driven(False)
    assert not beh.hand_driven
    beh.set_hand_driven(True)
    assert beh.hand_driven and not drift.is_set()
    beh.set_hand_driven(False)                        # IDLE and still again
    assert not beh.hand_driven and drift.is_set()


def test_fps_min_has_one_minimum_per_camera():
    assert fps_min("side", config) == config.SIDE_CAM_FPS_MIN
    assert fps_min("front", config) == config.CAM_FPS_MIN


def test_mask_dash_keeps_yellow_by_lab_b():
    img = np.zeros((2, 3, 3), np.uint8)
    img[:, 0] = (40, 200, 230)                        # yellow dash (BGR)
    img[:, 1] = (150, 220, 240)                       # pale, washed-out dash (b* 165)
    img[:, 2] = (75, 65, 60)                          # blue-grey road
    mask = mask_dash(img, config)
    assert mask[:, 0].all() and mask[:, 1].all() and not mask[:, 2].any()


def test_mask_dark_lines_finds_thin_lines_whatever_the_brightness():
    for ground in (120, 230):
        img = np.full((40, 40, 3), ground, np.uint8)
        img[:, 20:22] = ground - 80                   # a thin dark line
        mask = mask_dark_lines(img, config)
        assert mask[20, 20] and mask[20, 21]
        assert not mask[20, 5] and not mask[20, 35]


def test_roi_brightness_is_the_mean_v_inside_the_region():
    hsv = np.zeros((10, 10, 3), np.uint8)
    hsv[:5, :, 2] = 200
    hsv[5:, :, 2] = 40
    assert roi_brightness(hsv, (0, 0, 10, 5)) == pytest.approx(200.0)
    assert roi_brightness(hsv, (0, 0, 10, 10)) == pytest.approx(120.0)


def test_band_to_ground_uses_the_band_distance_and_scale():
    band = (100, 116, 0.9, 64, 0.002)                 # y_top, y_bottom, forward_m, half_road_px, m_per_px
    assert band_to_ground(160, band, 160) == (0.9, 0.0)
    forward, lateral = band_to_ground(210, band, 160)
    assert forward == 0.9 and lateral == pytest.approx(0.1)   # 50 px right


def test_fit_rms_is_the_root_mean_square_off_the_line():
    pts = [(0.7, 0.01), (0.9, -0.01), (1.1, 0.01), (1.3, -0.01)]
    assert fit_rms(pts, (0.0, 0.0)) == pytest.approx(0.01)
    assert fit_rms([(1.0, 0.5), (2.0, 1.0)], (0.5, 0.0)) == pytest.approx(0.0)


def test_make_hog_gives_one_window_of_the_configured_size():
    hog = make_hog(config.SIGN_CROP_PX, config.SIGN_HOG_BLOCK_PX, config.SIGN_HOG_STRIDE_PX,
                   config.SIGN_HOG_CELL_PX, config.SIGN_HOG_BINS)
    crop = np.zeros((config.SIGN_CROP_PX, config.SIGN_CROP_PX), np.uint8)
    assert hog.compute(crop).size == 1764            # config.py: 1,764 values at 64 px


def test_sign_drawing_accepts_no_sign():
    img = np.zeros((120, 160, 3), np.uint8)
    draw_sign_overlay(img, None, None, config)
    assert not img.any()                              # nothing to draw
    draw_sign_panel(img, (10, 10, 80, 80), None, None, None, config)
    assert not img.any()                              # no reading: no panel

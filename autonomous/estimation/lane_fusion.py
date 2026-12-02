"""The front camera's lane reading as one estimate at the rear axle.

The front camera is the only lane source (the side camera faces outwards
and sees no lane). Its reading is used only when it is fresh, measured
something and has conf > 0; otherwise the estimate is empty with conf 0.
"""
from robot_types import LaneEstimate


def is_fresh(obj, now, cfg):
    # True if obj exists and its t is within MAX_OBS_AGE_S of now.
    return obj is not None and now - obj.t <= cfg.MAX_OBS_AGE_S


def fuse_lane(front, now, cfg):
    # front: FrontResult or None.
    obs = _usable_front(front, now, cfg)
    if obs is None:
        return LaneEstimate(None, None, 0.0, now)
    return LaneEstimate(obs.lateral_m, obs.heading_err_rad, obs.conf, obs.t)


def _usable_front(front, now, cfg):
    # The front lane observation if fresh and measured, else None.
    if not is_fresh(front, now, cfg):
        return None
    lane = front.lane
    if lane.lateral_m is None or lane.conf <= 0:
        return None
    return lane

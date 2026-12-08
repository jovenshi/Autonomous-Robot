"""Steering for turns and for holding a heading across a junction.

Yaw and targets are in degrees, + = left (counter-clockwise), so a positive
yaw error (target left of current yaw) gives positive (left) steer.
"""
import math


def turn_steer(yaw_deg, target_deg, cfg):
    # P on yaw error, capped at TURN_MAX_STEER. Outside TURN_TOL_DEG never
    # below TURN_MIN_STEER (measured pivot deadband plus a margin) so the
    # pivot doesn't stall short; inside it 0, so the robot slows to a stop
    # in the band instead of creeping through it (and coasting on).
    error = target_deg - yaw_deg
    if abs(error) < cfg.TURN_TOL_DEG:
        return 0.0
    magnitude = min(cfg.TURN_MAX_STEER, max(cfg.TURN_MIN_STEER, abs(cfg.TURN_KP * error)))
    return math.copysign(magnitude, error)


def turn_done(yaw_deg, target_deg, yaw_rate_dps, settled, cfg):
    # Baseline settling (decisions 017, 026): settled = loops in a row so far
    # within TURN_TOL_DEG and turning slower than TURN_SETTLE_MAX_DPS (not
    # swinging through). -> (done, settled for the next loop); done once
    # TURN_SETTLE_FRAMES loops in a row qualify. (Assist (a), the
    # front-camera handoff, is turn step 5.)
    still = abs(yaw_rate_dps) < cfg.TURN_SETTLE_MAX_DPS
    settled = settled + 1 if abs(target_deg - yaw_deg) < cfg.TURN_TOL_DEG and still else 0
    return settled >= cfg.TURN_SETTLE_FRAMES, settled


def vision_turn_steer(front, direction, cfg):
    # Fallback when the IMU goes invalid mid-turn: pivot at VISION_TURN_STEER
    # (direction +1 = left, -1 = right) until the front camera sees the line
    # with conf >= TURN_HANDOFF_CONF and heading error under TURN_HANDOFF_DEG.
    steer = direction * cfg.VISION_TURN_STEER
    if front is None:
        return steer, False
    lane = front.lane
    done = (lane.conf >= cfg.TURN_HANDOFF_CONF and lane.heading_err_rad is not None
            and abs(math.degrees(lane.heading_err_rad)) < cfg.TURN_HANDOFF_DEG)
    return steer, done


def hold_steer(yaw_deg, target_deg, cfg):
    # Gentler P (HOLD_KP) to drive straight on road_yaw across a junction.
    steer = cfg.HOLD_KP * (target_deg - yaw_deg)
    return max(-cfg.STEER_MAX, min(cfg.STEER_MAX, steer))

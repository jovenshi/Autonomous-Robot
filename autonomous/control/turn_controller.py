"""Steering for turns and for holding a heading across a junction.

Yaw and targets are in degrees, + = left (counter-clockwise), so a positive
yaw error (target left of current yaw) gives positive (left) steer.
"""
import math


def turn_steer(yaw_deg, target_deg, yaw_rate_dps, cfg):
    # P on yaw error, capped at TURN_MAX_STEER. Outside TURN_TOL_DEG never
    # below TURN_MIN_STEER (measured pivot deadband plus a margin), which
    # keeps a moving pivot going; stopped there (turning slower than
    # TURN_STALL_DPS) never below TURN_BREAKAWAY_STEER, which starts it
    # again from rest (decision 043). Inside the band 0, so the robot slows
    # to a stop in the band instead of creeping through it (and coasting on).
    error = target_deg - yaw_deg
    if abs(error) < cfg.TURN_TOL_DEG:
        return 0.0
    floor = cfg.TURN_BREAKAWAY_STEER if abs(yaw_rate_dps) < cfg.TURN_STALL_DPS else cfg.TURN_MIN_STEER
    magnitude = min(cfg.TURN_MAX_STEER, max(floor, abs(cfg.TURN_KP * error)))
    return math.copysign(magnitude, error)


def turn_done(yaw_deg, target_deg, yaw_rate_dps, settled, cfg):
    # Baseline settling (decisions 017, 026): settled = loops in a row so far
    # within TURN_TOL_DEG and turning slower than TURN_SETTLE_MAX_DPS (not
    # swinging through). -> (done, settled for the next loop); done once
    # TURN_SETTLE_FRAMES loops in a row qualify. (Assist (a), the
    # front-camera handoff, is front_assist_done.)
    still = abs(yaw_rate_dps) < cfg.TURN_SETTLE_MAX_DPS
    settled = settled + 1 if abs(target_deg - yaw_deg) < cfg.TURN_TOL_DEG and still else 0
    return settled >= cfg.TURN_SETTLE_FRAMES, settled


def lane_lined_up(lane, conf_min, cfg):
    # A lane (LaneEstimate or FrontLaneObs) seen with conf >= conf_min and a
    # heading error under TURN_HANDOFF_DEG: the robot is on it and facing
    # along it. REACQUIRE's handoff, the front assist and the vision turn.
    return (lane is not None and lane.conf >= conf_min and lane.heading_err_rad is not None
            and abs(math.degrees(lane.heading_err_rad)) < cfg.TURN_HANDOFF_DEG)


def front_assist_done(yaw_deg, target_deg, lane, run, cfg):
    # Assist (a), turn step 5 (TURN_FRONT_ASSIST_ENABLED): the last pivot may
    # finish once it is within TURN_HANDOFF_DEG of the target and the front
    # camera has the new road's line lined up (lane_lined_up at
    # TURN_HANDOFF_CONF), for TURN_SETTLE_FRAMES loops in a row so one stray
    # frame can't end it. run = such loops so far. -> (done, run for the
    # next loop). REACQUIRE's checks still decide the handoff to LANE_FOLLOW.
    near = abs(target_deg - yaw_deg) < cfg.TURN_HANDOFF_DEG
    run = run + 1 if near and lane_lined_up(lane, cfg.TURN_HANDOFF_CONF, cfg) else 0
    return run >= cfg.TURN_SETTLE_FRAMES, run


def vision_turn_steer(front, direction, cfg):
    # Fallback when the IMU goes invalid mid-turn: pivot at VISION_TURN_STEER
    # (direction +1 = left, -1 = right) until the front camera sees the line
    # with conf >= TURN_HANDOFF_CONF and heading error under TURN_HANDOFF_DEG.
    steer = direction * cfg.VISION_TURN_STEER
    if front is None:
        return steer, False
    return steer, lane_lined_up(front.lane, cfg.TURN_HANDOFF_CONF, cfg)


def hold_steer(yaw_deg, target_deg, cfg):
    # Gentler P (HOLD_KP) to drive straight on road_yaw across a junction.
    steer = cfg.HOLD_KP * (target_deg - yaw_deg)
    return max(-cfg.STEER_MAX, min(cfg.STEER_MAX, steer))

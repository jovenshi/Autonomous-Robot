"""Chooses the steering source and speed for the current state.

During the Behaviour's judging pause (intersection quiz, every zone change)
and in DECIDE and STOP_HOLD the robot stands still. CROSS holds the road's
direction across the junction with hold_steer on road_yaw (steer 0 without a
valid IMU or road yaw). TURN raises until turn step 2.
"""
from control.speed_governor import target_speed
from control.turn_controller import hold_steer
from estimation.road_yaw import off_road_deg
from robot_types import LANE_STATES, DriveCmd, State

_STOPPED_STATES = (State.IDLE, State.DECIDE, State.STOP_HOLD, State.SAFE_STOP)


def drive_for_state(state, est, imu, behaviour, lane_ctrl, front, cfg, road_yaw=None):
    if state in _STOPPED_STATES:
        return DriveCmd(speed=0.0, steer=0.0)
    if behaviour is not None and behaviour.paused:
        lane_ctrl.reset()                  # no stale smoothing when it drives on
        return DriveCmd(speed=0.0, steer=0.0)
    off = off_road_deg(imu, road_yaw)
    if behaviour is not None and behaviour.recovering and off is not None:
        # Behaviour.step found the robot knocked more than RECOVER_DEG off the
        # road's direction (decided there only, decision 012): pivot back in
        # place (keeps the robot over the line), then lane control re-centres.
        lane_ctrl.reset()
        steer = max(cfg.TURN_MIN_STEER, min(cfg.STEER_MAX, cfg.TURN_KP * abs(off)))
        return DriveCmd(speed=0.0, steer=steer if off > 0 else -steer)
    if state in LANE_STATES:
        speed = target_speed(state, est, cfg)
        steer = lane_ctrl.update(est, _yaw_rate(imu), 1.0 / cfg.CONTROL_HZ, speed)
        return DriveCmd(speed=speed, steer=_arc_limit(steer, speed, cfg))
    if state == State.CROSS:
        steer = hold_steer(imu.yaw_deg, road_yaw.yaw_deg, cfg) if off is not None else 0.0
        return DriveCmd(speed=target_speed(state, est, cfg), steer=steer)
    raise NotImplementedError(f"drive_for_state: {state.name} is built in turn step 2")


def _arc_limit(steer, speed, cfg):
    # Caps steer to a fraction of speed so the inner wheel slows but keeps
    # rolling forward: the robot arcs back to centre instead of pivoting.
    limit = cfg.LANE_STEER_SPEED_RATIO * speed
    return max(-limit, min(limit, steer))


def _yaw_rate(imu):
    # IMU yaw rate for damping; 0 when there is no valid IMU (no damping).
    if imu is None or not imu.valid:
        return 0.0
    return imu.yaw_rate_dps

"""Chooses the steering source and speed for the current state.

During the Behaviour's judging pause (intersection quiz, every zone change)
and in DECIDE and STOP_HOLD the robot stands still. CROSS holds the road's
direction across the junction with hold_steer on road_yaw (steer 0 without a
valid IMU or road yaw). TURN advances on road_yaw, then pivots by the IMU to
its target (Turn service). SEARCH first holds road_yaw at APPROACH_SPEED, as
APPROACH's hold does, then stands still and pivots to face road_yaw until the
Behaviour finds the pivot done (Behaviour.search_phase; decisions 049, 059).
FINISHED drives onto the end mat like CROSS, at APPROACH_SPEED, then stands
still (decision 041).
"""
from control.speed_governor import target_speed
from control.turn_controller import hold_steer, turn_steer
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
        steer = max(cfg.TURN_MIN_STEER, min(cfg.STEER_MAX, cfg.RECOVER_KP * abs(off)))
        return DriveCmd(speed=0.0, steer=steer if off > 0 else -steer)
    if state == State.APPROACH and behaviour is not None and behaviour.approach_hold and off is not None:
        # The lane went weak on the approach (a T-junction's far side has no
        # line): hold road_yaw into the junction, as CROSS does (decision 037).
        lane_ctrl.reset()
        return DriveCmd(speed=cfg.APPROACH_SPEED, steer=hold_steer(imu.yaw_deg, road_yaw.yaw_deg, cfg))
    if state in LANE_STATES:
        speed = target_speed(state, est, cfg)
        steer = lane_ctrl.update(est, _yaw_rate(imu), 1.0 / cfg.CONTROL_HZ, speed)
        return DriveCmd(speed=speed, steer=_arc_limit(steer, speed, cfg))
    if state == State.SEARCH:
        phase = behaviour.search_phase if behaviour is not None else None
        if phase not in ("hold", "pivot") or off is None:
            return DriveCmd(speed=0.0, steer=0.0)
        if phase == "hold":
            lane_ctrl.reset()
            return DriveCmd(speed=cfg.APPROACH_SPEED, steer=hold_steer(imu.yaw_deg, road_yaw.yaw_deg, cfg))
        return DriveCmd(speed=cfg.TURN_SPEED,
                        steer=turn_steer(imu.yaw_deg, road_yaw.yaw_deg, imu.yaw_rate_dps, cfg))
    if state == State.CROSS:
        steer = hold_steer(imu.yaw_deg, road_yaw.yaw_deg, cfg) if off is not None else 0.0
        return DriveCmd(speed=target_speed(state, est, cfg), steer=steer)
    if state == State.TURN:
        return _turn_drive(imu, behaviour, cfg)
    if state == State.FINISHED:
        if behaviour is None or behaviour.finish_phase != "onto_mat" or off is None:
            return DriveCmd(speed=0.0, steer=0.0)
        lane_ctrl.reset()
        return DriveCmd(speed=cfg.APPROACH_SPEED, steer=hold_steer(imu.yaw_deg, road_yaw.yaw_deg, cfg))
    raise NotImplementedError(f"drive_for_state: no motion for {state.name}")


def _turn_drive(imu, behaviour, cfg):
    # TURN (Turn service, phases): the advance and a left turn's diagonal
    # drive at APPROACH_SPEED with hold_steer on the phase's heading (steer 0
    # without a valid IMU, as CROSS); the pivots turn_steer to it at
    # TURN_SPEED, stopped without a fresh IMU to steer by.
    phase = behaviour.turn_phase if behaviour is not None else None
    have_imu = imu is not None and imu.valid
    if phase in ("advance", "diagonal"):
        steer = hold_steer(imu.yaw_deg, behaviour.turn_heading_deg, cfg) if have_imu else 0.0
        return DriveCmd(speed=cfg.APPROACH_SPEED, steer=steer)
    if phase in ("pivot1", "pivot") and have_imu:
        return DriveCmd(speed=cfg.TURN_SPEED,
                        steer=turn_steer(imu.yaw_deg, behaviour.turn_heading_deg, imu.yaw_rate_dps, cfg))
    return DriveCmd(speed=0.0, steer=0.0)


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

"""Behaviour state machine: decides who steers and how fast.

step() runs once per control loop: commands first (START, STOP), then
safety, then the current state's handler. drive_for_state() turns the
resulting state into a DriveCmd.

Working now: IDLE, LANE_FOLLOW, SAFE_STOP (straight driving); in DRIVE,
junctions by the voted sign (turn plan step 1): LANE_FOLLOW -> APPROACH when a
pass starts -> DECIDE on reaching the PAUSE zone, resolved in the same step
(decision 020) -> STOP_HOLD for STOP_HOLD_S then DECIDE again with the pause
served (PAUSE, decision 009; then CROSS), CROSS (STRAIGHT), or TURN (LEFT,
RIGHT, or DEFAULT_ACTION with no sign, decision 042: advance to TURN_PIVOT_S_M, or to the
side camera's line with assist (b), decision 035; pivot to
road_yaw +/- TURN_ANGLE_DEG, then REACQUIRE; turn step 2; faults in
docs/DESIGN.md's Failure outcomes, turn step 3); FINISHED at the end of the
course (decision 041: the front camera sees the black end mat -> hold
road_yaw onto it until the side camera reads it too, then stop); and for the
intersection quiz (RunMode.QUIZ_INTERSECTION; docs/DESIGN.md, Run modes and the
behaviour state machine) APPROACH, CROSS and REACQUIRE, driven by the LocationObs:
    LANE_FOLLOW -> APPROACH in READ_SIGN and PAUSE
                -> CROSS (hold_steer on road_yaw) in ENTERING, TURN, EXITING
                -> REACQUIRE in CONTINUE after the junction
                -> LANE_FOLLOW once the lane is found again, on to the next
                   junction (the run goes on until STOP).
At every zone change while moving, `paused` is set for ZONE_PAUSE_S
(drive_for_state stops the robot) so the judge can check the zone; DRIVE
has no judging pause. DRIVE_PAUSED (decision 057) is DRIVE with the same
pause at each zone change, except those met in TURN. LANE_CENTRE (Station 3, decision 051) runs on DRIVE's
path (DRIVE_MODES) with no signs read and DECIDE always CROSS. QUIZ_SIGNS and
MANUAL_COURSE stay in IDLE. A lane lost in LANE_FOLLOW
or REACQUIRE, with a fresh IMU and road_yaw, is searched for in SEARCH
(decisions 049, 059: hold road_yaw for SEARCH_HOLD_M, then pivot to face it
and wait for the lane; LANE_FOLLOW once it is back). The override (a toggle,
decision 059) takes the hold's cap and the stopped search away.
"""

from control.turn_controller import front_assist_done, lane_lined_up, turn_done
from estimation.lane_fusion import is_fresh
from estimation.road_yaw import off_road_deg
from robot_types import DRIVE_MODES, LANE_STATES, Action, RunMode, SignType, State, UiCommand, Zone

_MODE_COMMANDS = {UiCommand.MODE_DRIVE: RunMode.DRIVE,
                  UiCommand.MODE_INTERSECTION: RunMode.QUIZ_INTERSECTION,
                  UiCommand.MODE_SIGNS: RunMode.QUIZ_SIGNS,
                  UiCommand.MODE_MANUAL: RunMode.MANUAL_COURSE,
                  UiCommand.MODE_LANE: RunMode.LANE_CENTRE,
                  UiCommand.MODE_DRIVE_PAUSED: RunMode.DRIVE_PAUSED}
# Modes that never start a run: the robot stays in IDLE, driven by hand if at all.
_NO_START_MODES = (RunMode.QUIZ_SIGNS, RunMode.MANUAL_COURSE)
# Modes with no location service: Behaviour.location is None.
_NO_LOCATION_MODES = (RunMode.QUIZ_SIGNS, RunMode.MANUAL_COURSE)

_MOVING_STATES = LANE_STATES + (State.TURN, State.CROSS, State.SEARCH)
# Modes with a judging pause of ZONE_PAUSE_S at each zone change while moving;
# DRIVE_PAUSED starts none in TURN (decision 057).
_JUDGING_PAUSE_MODES = (RunMode.QUIZ_INTERSECTION, RunMode.DRIVE_PAUSED)
# States that steer from IMU yaw: a stale IMU stops the robot only here.
_IMU_STEER_STATES = (State.TURN, State.CROSS, State.FINISHED, State.SEARCH)
# States where the end of the course is looked for (decision 041): never TURN,
# whose pivots can face the carpet beyond the mat's edge.
_END_CHECK_STATES = LANE_STATES + (State.CROSS,)
# States where the robot stands still long enough to measure gyro drift.
_STILL_STATES = (State.IDLE, State.STOP_HOLD)
# Intersection quiz: the state each zone of a pass calls for.
_APPROACH_ZONES = (Zone.READ_SIGN, Zone.PAUSE)
_CROSS_ZONES = (Zone.ENTERING, Zone.TURN, Zone.EXITING)


class Behaviour:
    def __init__(self, cfg, signs_enabled=None, exposure_hold=None, drift_request=None):
        # signs_enabled, exposure_hold: threading.Event flags read by the
        # camera threads; drift_request: read by the IMU thread. None when
        # not wired (tests, tools).
        self.cfg = cfg
        self.signs_enabled = signs_enabled
        self.exposure_hold = exposure_hold
        self.drift_request = drift_request
        self.mode = RunMode[cfg.START_MODE]
        self.state = None
        self.state_t = 0.0                 # time the current state was entered
        self.stop_reason = None            # why SAFE_STOP was entered
        self._start_requested = False
        self._lane_seen_t = 0.0
        self._recover_t = None             # when the current pivot back to the road began
        self.location = None               # newest LocationObs (DRIVE and the intersection quiz; None in Sign Reading)
        self.paused = False                # judging pause: drive_for_state stops the robot
        self._zone = None                  # zone last seen, for the judging pause
        self._pause_until = None
        self._last_step_t = None
        self._moving_s = 0.0               # time in this state not spent paused
        self._reacquire_run = 0            # REACQUIRE or SEARCH loops in a row meeting the handoff rule
        self._wrong_run = 0                # REACQUIRE loops in a row: lane right, IMU off (wrong branch)
        self.reacquire_s = None            # driving time in REACQUIRE, set each REACQUIRE step (loop log)
        self._stop_done = False            # this junction's PAUSE served (STOP_HOLD done)
        self._pass_sign = None             # DRIVE: the newest sign voted for the junction ahead, until its DECIDE
        self._pass_decided = False         # DRIVE: DECIDE has run this pass (sign reading ends)
        self.hand_driven = False           # driven by hand (control/manual.py) this loop
        self.recovering = False            # pivoting back to the road: decided here, done by drive_for_state
        self.approach_hold = False         # APPROACH: the lane went weak; drive_for_state holds road_yaw (037)
        self.search_phase = None           # SEARCH: "hold" (road_yaw, driving), "pivot" (to face it), "wait" (049, 059)
        self._search_hold_s = None         # SEARCH: _moving_s at which the hold ends (its cap; once ended, when it did)
        self.override = False              # operator's toggle: no "lane lost" stop, the hold uncapped (059)
        # This turn only (Turn service, Contract), cleared on leaving TURN:
        self.turn_direction = None         # +1 left, -1 right
        self.yaw_target_deg = None         # road_yaw +/- TURN_ANGLE_DEG, set on entry
        self.turn_phase = None             # advance, pivot1, diagonal (left) or pivot; drive_for_state steers by it
        self.turn_heading_deg = None       # the heading this phase holds (advance, diagonal) or pivots to
        self._road_deg = None              # road_yaw at TURN entry
        self._phase_t = None               # when the current phase began
        self._diagonal_s = None            # the left turn's diagonal, timed at pivot1's end
        self._settled = 0                  # pivot loops in a row within TURN_TOL_DEG
        self._assist_run = 0               # last-pivot loops in a row the front assist accepts
        self._line_seen = False            # assist (b): a side line reading accepted this advance
        self._line_run = 0                 # new side frames in a row with the line at or past the point
        self._line_seq = None              # the last side frame counted
        self._line_miss = 0                # new side frames in a row without an accepted reading
        self._line_lost = False            # the line read this advance is gone (misses, or no fresh side frame)
        self.turn_finished = None          # direction of a turn finished this step (main: after_turn)
        # End of the course (decision 041):
        self.finish_phase = None           # FINISHED: "onto_mat" (holding road_yaw) or "stopped"
        self._finish_stop_s = None         # FINISHED: _moving_s at which to stop (side read the mat + END_EXTRA_M)
        self._end_front_run = 0            # front frames in a row showing the end mat
        self._end_front_seq = None         # the last front frame counted
        self._end_side_run = 0             # FINISHED: new side frames in a row reading the band as road
        self._end_grass_seen = False       # FINISHED: the side has read grass since the cue (the mat counts after it)
        self._end_side_seq = None          # the last side frame counted
        self._fault = None                 # SAFE_STOP reason a handler gives with its next state
        self._enter(State.IDLE, 0.0)

    def step(self, front, side, lane, road_yaw, sign, imu, commands, motor_error, now,
             location=None):
        # commands: list of UiCommand; motor_error: SabertoothDriver.serial_error;
        # sign: the SignVote (or None); location: LocationObs (DRIVE and the
        # intersection quiz), or None.
        self.location = location if self.mode not in _NO_LOCATION_MODES else None
        self.turn_finished, self._fault, self.reacquire_s = None, None, None
        self._update_pause(now)
        if self._apply_commands(commands, now):
            return self.state
        self._latch_sign(sign)
        if lane is not None and lane.lateral_err_m is not None:
            self._lane_seen_t = now
        self.recovering = self._recovering(imu, road_yaw, now)
        if self.recovering:
            # Pivoting back to the road (control/command.py): the line is
            # expected to be out of view, for up to RECOVER_TIMEOUT_S.
            if self._recover_t is None:
                self._recover_t = now
            if now - self._recover_t > self.cfg.RECOVER_TIMEOUT_S:
                self._enter(State.SAFE_STOP, now, "could not turn back to the road")
                return self.state
            self._lane_seen_t = now
        else:
            self._recover_t = None
        self._update_approach_hold(lane, imu, road_yaw, now)
        if self.state in _MOVING_STATES or self.finish_phase == "onto_mat":
            reason = self._check_safety(lane, imu, motor_error, now)
            if reason == "lane lost" and self._can_search(imu, road_yaw, now):
                self._start_search(imu, road_yaw, now)
                return self.state
            if reason is not None:
                self._enter(State.SAFE_STOP, now, reason)
                return self.state
        if self._end_mat_ahead(front):
            self._start_finish(road_yaw, now)
            return self.state
        next_state = self._handler(self.state)(front, side, lane, road_yaw, sign, imu, now)
        if next_state != self.state:
            self._enter(next_state, now, self._fault)
        if self.state == State.DECIDE:
            self._decide(road_yaw, now)    # in the same step: no stopped loop (decision 020)
        self._set_sign_flag()              # DRIVE's reading window moves with s
        return self.state

    def _apply_commands(self, commands, now):
        # STOP from any state -> IDLE. START in SAFE_STOP or FINISHED -> IDLE; START in
        # IDLE is remembered for _on_idle, except in _NO_START_MODES, where
        # the robot never moves. A mode command is obeyed only in IDLE. True if
        # the state changed here.
        if UiCommand.OVERRIDE in commands:
            self.override = not self.override
            print("Override on: no 'lane lost' stop; a lost lane holds road_yaw with no cap" if self.override
                  else "Override off")
        if UiCommand.STOP in commands and self.state != State.IDLE:
            self._enter(State.IDLE, now)
            return True
        self._apply_mode(commands)
        if UiCommand.START in commands:
            if self.state in (State.SAFE_STOP, State.FINISHED):
                self._enter(State.IDLE, now)
                return True
            if self.state == State.IDLE and self.mode not in _NO_START_MODES:
                self._start_requested = True
        return False

    def _apply_mode(self, commands):
        # The last mode command wins; ignored outside IDLE.
        if self.state != State.IDLE:
            return
        for command in commands:
            if command in _MODE_COMMANDS and _MODE_COMMANDS[command] != self.mode:
                self.mode = _MODE_COMMANDS[command]
                self._start_requested = False
                self._set_sign_flag()

    def _recovering(self, imu, road_yaw, now):
        # True while knocked more than RECOVER_DEG off the road's direction
        # in a lane state, with a fresh IMU to steer back by.
        if self.state not in LANE_STATES or imu is None or now - imu.t > self.cfg.MAX_OBS_AGE_S:
            return False
        off = off_road_deg(imu, road_yaw)
        return off is not None and abs(off) > self.cfg.RECOVER_DEG

    def _update_approach_hold(self, lane, imu, road_yaw, now):
        # APPROACH (decision 037): once the fused lane conf drops below
        # LANE_CONF_WARN, road_yaw is held to the junction until APPROACH
        # ends, and the lane may stay lost meanwhile. Needs a fresh, valid
        # IMU and road_yaw, else lane control as before.
        steerable = (imu is not None and now - imu.t <= self.cfg.MAX_OBS_AGE_S
                     and off_road_deg(imu, road_yaw) is not None)
        if self.state != State.APPROACH or not steerable:
            self.approach_hold = False
            return
        conf = lane.conf if lane is not None else 0.0
        if not self.approach_hold and conf < self.cfg.LANE_CONF_WARN:
            print(f"APPROACH: holding road_yaw (lane conf {conf:.2f})")
        self.approach_hold = self.approach_hold or conf < self.cfg.LANE_CONF_WARN
        if self.approach_hold:
            self._lane_seen_t = now

    def _check_safety(self, lane, imu, motor_error, now):
        # Reason to stop, or None.
        if motor_error:
            return "motor serial error"
        if self.state in _IMU_STEER_STATES:
            # Never steer, or finish a turn, on missing heading data (019).
            if imu is None or not imu.valid:
                return "IMU invalid"
            if now - imu.t > self.cfg.MAX_OBS_AGE_S:
                return "IMU data stale"
        if self.state in LANE_STATES and now - self._lane_seen_t > self.cfg.LANE_LOST_TIMEOUT_S:
            return "lane lost"
        return None

    def _can_search(self, imu, road_yaw, now):
        # Decision 049 (Option A): a lane lost in LANE_FOLLOW or REACQUIRE is
        # searched for (SEARCH) with a fresh, valid IMU and road_yaw anchored
        # this run; else "lane lost" as before. APPROACH keeps its own rules.
        return (self.state in (State.LANE_FOLLOW, State.REACQUIRE) and is_fresh(imu, now, self.cfg)
                and off_road_deg(imu, road_yaw) is not None)

    def _update_pause(self, now):
        # A judging pause of ZONE_PAUSE_S at every zone change while moving,
        # and the time in this state not spent paused (for CROSS_TIMEOUT_S).
        # The time since the last step counts as driving only if the robot
        # was not paused during it.
        if self._last_step_t is not None and not self.paused:
            self._moving_s += max(0.0, now - self._last_step_t)
        self._last_step_t = now
        zone = self.location.zone if self.location is not None else None
        if (self.mode in _JUDGING_PAUSE_MODES and self.state in _MOVING_STATES
                and not (self.mode == RunMode.DRIVE_PAUSED and self.state == State.TURN)
                and zone is not None and self._zone is not None and zone != self._zone):
            self._pause_until = now + self.cfg.ZONE_PAUSE_S
        self._zone = zone
        self.paused = self._pause_until is not None and now < self._pause_until

    def _pass_target(self):
        # The state a junction pass calls for at this location (the quiz's
        # zones; DRIVE uses it too), or None (no location, or no pass under way).
        loc = self.location
        if loc is None or loc.dist_to_centre_m is None:
            return None
        if loc.zone in _APPROACH_ZONES:
            return State.APPROACH
        if loc.zone in _CROSS_ZONES:
            return State.CROSS
        if loc.zone == Zone.CONTINUE and loc.turn_point_ready:
            return State.REACQUIRE         # CONTINUE after the TURN zone: past the junction
        return None                        # CONTINUE before READ_SIGN

    def _handler(self, state):
        return {
            State.IDLE: self._on_idle,
            State.LANE_FOLLOW: self._on_lane_follow,
            State.APPROACH: self._on_approach,
            State.STOP_HOLD: self._on_stop_hold,
            State.TURN: self._on_turn,
            State.CROSS: self._on_cross,
            State.REACQUIRE: self._on_reacquire,
            State.SEARCH: self._on_search,
            State.SAFE_STOP: self._on_safe_stop,
            State.FINISHED: self._on_finished,
        }.get(state, self._not_built)

    def _on_idle(self, front, side, lane, road_yaw, sign, imu, now):
        # After START: go once the gyro is calibrated, at once if there is no
        # IMU, or after IMU_CALIB_WAIT_S with a warning.
        if not self._start_requested:
            return State.IDLE
        if imu is None or imu.calib_gyro == 3:
            return State.LANE_FOLLOW
        if now - self.state_t >= self.cfg.IMU_CALIB_WAIT_S:
            print("Warning: starting with the IMU gyro not calibrated")
            return State.LANE_FOLLOW
        return State.IDLE

    def _on_lane_follow(self, front, side, lane, road_yaw, sign, imu, now):
        # On to APPROACH as a pass starts (in the intersection quiz straight
        # to CROSS if it is first seen from ENTERING on; in DRIVE_MODES always
        # APPROACH, so DECIDE still runs). After REACQUIRE the robot drives on
        # here, through CONTINUE, to the next junction. DRIVE_MODES: a pass already
        # decided isn't approached again. A turn hands back to LANE_FOLLOW
        # near s = 0, still in the TURN or EXITING zone of the same pass, and
        # APPROACH would DECIDE again on the held sign and turn a second time.
        if self.mode in DRIVE_MODES and self._pass_decided:
            return State.LANE_FOLLOW
        target = self._pass_target()
        if target in (State.APPROACH, State.CROSS):
            return State.APPROACH if self.mode in DRIVE_MODES else target
        return State.LANE_FOLLOW

    def _on_approach(self, front, side, lane, road_yaw, sign, imu, now):
        # Lane control at APPROACH_SPEED. DRIVE_MODES: DECIDE on reaching the PAUSE
        # zone (decision 009). Quiz: on through READ_SIGN and PAUSE, CROSS
        # from ENTERING. Back to LANE_FOLLOW if the pass is lost.
        target = self._pass_target()
        if target is None:
            return State.LANE_FOLLOW
        if self.mode in DRIVE_MODES:
            return State.DECIDE if self.location.pause_point_ready else State.APPROACH
        return target

    def _latch_sign(self, vote):
        # DRIVE (decisions 024, 038): the newest voted sign is held for the
        # junction ahead until its DECIDE uses it, though the voter drops it
        # SIGN_CLEAR_FRAMES after the sign leaves the view, and across a pass
        # change: a sign read past the last junction or between passes is
        # the next one's. A NONE vote never replaces a sign. Votes only come
        # while _reading_signs. The pass's "decided" clears when it ends.
        if self.location is None or self.location.dist_to_centre_m is None:
            self._pass_decided = False
        if vote is not None and vote.sign != SignType.NONE:
            self._pass_sign = vote

    def _reading_signs(self):
        # DRIVE (decision 038): signs are read in LANE_FOLLOW between passes
        # and once the pass is past its junction (decided, TURN zone on), for
        # the next junction; in a pass not yet decided, in LANE_FOLLOW and
        # APPROACH until DECIDE. SEARCH's hold reads as LANE_FOLLOW (059).
        loc = self.location
        following = self.state == State.LANE_FOLLOW or self._search_holding()
        if not (following or self.state == State.APPROACH) or loc is None:
            return False
        if loc.dist_to_centre_m is None:
            return following
        if self._pass_decided:
            return following and loc.turn_point_ready
        return True

    def _decide(self, road_yaw, now):
        # DECIDE: this pass's latched sign (or none) -> the action, entered
        # at once. PAUSE -> STOP_HOLD; STRAIGHT (and a served PAUSE) -> CROSS
        # (decision 005); LEFT, RIGHT (and the UNKNOWN fallback, DEFAULT_ACTION,
        # decision 042) -> TURN. LANE_CENTRE (decision 051): every junction
        # as a STRAIGHT sign, whatever was read, so nothing turns the robot.
        self._pass_decided = True
        vote, self._pass_sign = self._pass_sign, None   # used: never carried to the next junction
        sign = vote.sign if vote is not None else None
        if self.mode == RunMode.LANE_CENTRE:
            sign = SignType.STRAIGHT
        action = choose_action(sign, self._stop_done, self.cfg)
        print(f"DECIDE: {action.name}")
        if action == Action.PAUSE:
            self._enter(State.STOP_HOLD, now)
        elif action == Action.STRAIGHT:
            self._enter(State.CROSS, now)
        else:
            self._start_turn(1 if action == Action.LEFT else -1, road_yaw, now)

    def _start_turn(self, direction, road_yaw, now):
        # Turn service, phase 0: the target is road_yaw +/- TURN_ANGLE_DEG;
        # with no road direction anchored this run, SAFE_STOP (decision 019).
        if road_yaw is None or not road_yaw.valid:
            self._enter(State.SAFE_STOP, now, "no road direction")
            return
        self._enter(State.TURN, now)
        self.turn_direction = direction
        self._road_deg = road_yaw.yaw_deg
        self.yaw_target_deg = road_yaw.yaw_deg + direction * self.cfg.TURN_ANGLE_DEG
        self._line_seen, self._line_run, self._line_seq = False, 0, None
        self._line_miss, self._line_lost = 0, False
        self._set_phase("advance", road_yaw.yaw_deg, now)

    def _set_phase(self, phase, heading_deg, now):
        self.turn_phase, self.turn_heading_deg, self._phase_t, self._settled = phase, heading_deg, now, 0
        self._assist_run = 0

    def _on_turn(self, front, side, lane, road_yaw, sign, imu, now):
        # Turn service phases. Right (and the baseline): advance on road_yaw
        # to TURN_PIVOT_S_M, pivot to the target. Left (decision 025):
        # advance to TURN_LEFT_PIVOT1_S_M, pivot to TURN_LEFT_PIVOT1_DEG,
        # drive the timed diagonal along it, pivot to the target. A pivot
        # ends when turn_done settles (017), within TURN_TIMEOUT_S of its
        # start (010); the advance is capped by TURN_ADVANCE_MAX_S of driving
        # from TURN entry (007; DRIVE_PAUSED's Pause-zone stop runs into it, 057). With TURN_SIDE_ASSIST_ENABLED (assist (b), decision
        # 035) the advance ends on the side camera's line instead (_advance_end).
        # Then REACQUIRE, main turning road_yaw (after_turn).
        phase = self.turn_phase
        if phase == "advance":
            return self._turn_advance(side, now)
        if phase == "diagonal":
            if now - self._phase_t >= self._diagonal_s:
                self._set_phase("pivot", self.yaw_target_deg, now)
            return State.TURN
        return self._turn_pivot(imu, lane, now)

    def _turn_advance(self, side, now):
        cfg = self.cfg
        left = self.turn_direction > 0
        loc = self.location
        s = -loc.dist_to_centre_m if loc is not None and loc.dist_to_centre_m is not None else None
        if s is None:                      # the pass ended or was lost (decision 019)
            self._fault = "junction position lost"
            return State.SAFE_STOP
        by = self._advance_end(side, s, left, now)
        if by is not None:
            if left:
                self._set_phase("pivot1", self._road_deg + cfg.TURN_LEFT_PIVOT1_DEG, now)
            else:
                self._set_phase("pivot", self.yaw_target_deg, now)
            print(f"TURN: {self.turn_phase} at s {s:+.2f} ({by})")
        elif self._moving_s > cfg.TURN_ADVANCE_MAX_S:     # pauses not counted (057)
            self._fault = "advance did not reach the junction centre"
            return State.SAFE_STOP
        return State.TURN

    def _advance_end(self, side, s, left, now):
        # What ends the advance this loop, as printed ("s", "line +0.4 cm",
        # "s, no line", "s, line lost"), or None. Baseline: s at the pivot
        # point. Assist (b): the line at its point (_line_reached): right
        # turns at SIDE_AXLE_LINE_TOL_M, the left turn's pivot 1 at
        # TURN_LEFT_PIVOT1_LINE_M + SIDE_LEFT_LINE_LEAD_M (decisions 035,
        # 039); s only when no line was read this advance, or
        # SIDE_ASSIST_S_LATE_M past the point when one was read and then lost.
        cfg = self.cfg
        s_point = cfg.TURN_LEFT_PIVOT1_S_M if left else cfg.TURN_PIVOT_S_M
        if not cfg.TURN_SIDE_ASSIST_ENABLED:
            return "s" if s >= s_point else None
        line_point = (cfg.TURN_LEFT_PIVOT1_LINE_M + cfg.SIDE_LEFT_LINE_LEAD_M if left
                      else cfg.SIDE_AXLE_LINE_TOL_M)
        if self._line_reached(side, s, line_point, now):
            return f"line {side.axle_line_x_m * 100:+.1f} cm"
        if not self._line_seen:
            return "s, no line" if s >= s_point else None
        if self._line_lost and s >= s_point + cfg.SIDE_ASSIST_S_LATE_M:
            return "s, line lost"
        return None

    def _line_reached(self, side, s, point, now):
        # Assist (b): counts each new, fresh side frame. A reading further
        # than SIDE_FIX_GATE_M from where s puts the line (-s) is ignored;
        # SIDE_AXLE_LINE_FRAMES in a row at or below point (m ahead of the
        # rear axle) -> True. The line is lost after SIDE_AXLE_LINE_FRAMES
        # new frames in a row without an accepted reading, or with no fresh
        # side frame.
        cfg = self.cfg
        if not is_fresh(side, now, cfg):
            self._line_lost = True
            return False
        if side.seq == self._line_seq:
            return False
        self._line_seq = side.seq
        x = side.axle_line_x_m
        if x is None or abs(x + s) > cfg.SIDE_FIX_GATE_M:
            self._line_run, self._line_miss = 0, self._line_miss + 1
            self._line_lost = self._line_miss >= cfg.SIDE_AXLE_LINE_FRAMES
            return False
        self._line_seen, self._line_miss, self._line_lost = True, 0, False
        self._line_run = self._line_run + 1 if x <= point else 0
        return self._line_run >= cfg.SIDE_AXLE_LINE_FRAMES

    def _turn_pivot(self, imu, lane, now):
        cfg = self.cfg
        if now - self._phase_t > cfg.TURN_TIMEOUT_S:
            self._fault = "first pivot timeout" if self.turn_phase == "pivot1" else "turn timeout"
            return State.SAFE_STOP
        done, self._settled = turn_done(imu.yaw_deg, self.turn_heading_deg, imu.yaw_rate_dps,
                                        self._settled, cfg)
        if not done and self.turn_phase == "pivot" and cfg.TURN_FRONT_ASSIST_ENABLED:
            done, self._assist_run = front_assist_done(imu.yaw_deg, self.turn_heading_deg, lane,
                                                       self._assist_run, cfg)
            if done:
                print(f"TURN: pivot ended by the front camera at yaw {imu.yaw_deg:+.1f} "
                      f"(target {self.turn_heading_deg:+.1f}), lane conf {lane.conf:.2f}")
        if not done:
            return State.TURN
        if self.turn_phase == "pivot":
            self.turn_finished = self.turn_direction
            return State.REACQUIRE
        return self._start_diagonal(imu, now)

    def _start_diagonal(self, imu, now):
        # Times TURN_LEFT_DIAGONAL_M at APPROACH_SPEED from the learned speed,
        # or TURN_SPEED_FALLBACK_MPS_PER_UNIT without a fresh one.
        cfg = self.cfg
        self._diagonal_s, mps, source = self._approach_time_s(cfg.TURN_LEFT_DIAGONAL_M)
        print(f"TURN: pivot1 settled at yaw {imu.yaw_deg:+.1f} (target {self.turn_heading_deg:+.1f}); "
              f"diagonal {cfg.TURN_LEFT_DIAGONAL_M:.2f} m in {self._diagonal_s:.2f} s at {mps:.3f} m/s per unit ({source})")
        if self._diagonal_s > cfg.TURN_DIAGONAL_MAX_S:
            self._fault = "diagonal over its time limit"
            return State.SAFE_STOP
        self._set_phase("diagonal", self.turn_heading_deg, now)
        return State.TURN

    def _approach_time_s(self, dist_m):
        # (s, m/s per unit, source) to drive dist_m at APPROACH_SPEED: the
        # learned speed, or TURN_SPEED_FALLBACK_MPS_PER_UNIT without a fresh one.
        learned = self.location.speed_mps_per_unit if self.location is not None else None
        mps, source = (learned, "learned") if learned else (self.cfg.TURN_SPEED_FALLBACK_MPS_PER_UNIT, "fallback")
        return dist_m / (mps * self.cfg.APPROACH_SPEED), mps, source

    def _on_stop_hold(self, front, side, lane, road_yaw, sign, imu, now):
        # Stopped for STOP_HOLD_S (gyro drift is measured), then DECIDE
        # again with the pause served.
        if now - self.state_t >= self.cfg.STOP_HOLD_S:
            self._stop_done = True
            return State.DECIDE
        return State.STOP_HOLD

    def _on_cross(self, front, side, lane, road_yaw, sign, imu, now):
        # hold_steer on road_yaw from ENTERING to the end of EXITING, then
        # REACQUIRE. After CROSS_TIMEOUT_S of driving (pauses not counted),
        # or if the pass is lost, REACQUIRE: the lane controller takes over.
        target = self._pass_target()
        if target == State.REACQUIRE:
            return target
        if target is None or self._moving_s > self.cfg.CROSS_TIMEOUT_S:
            return State.REACQUIRE
        return State.CROSS

    def _on_reacquire(self, front, side, lane, road_yaw, sign, imu, now):
        # Lane control at REACQUIRE_SPEED. Handoff (decision 006):
        # LANE_FOLLOW after REACQUIRE_FRAMES loops in a row with a confident
        # lane, its heading error and the IMU's error to road_yaw both under
        # TURN_HANDOFF_DEG. road_yaw isn't anchored in REACQUIRE, so after a
        # turn it is the turn's target (main: after_turn) and after CROSS the
        # road. The lane right but the IMU off for as many loops: "wrong
        # branch". Heading data unusable: no handoff. REACQUIRE_TIMEOUT_S of
        # driving (pauses not counted): "lane not reacquired".
        cfg = self.cfg
        self.reacquire_s = self._moving_s
        lane_ok = lane_lined_up(lane, cfg.REACQUIRE_CONF, cfg)
        off = off_road_deg(imu, road_yaw) if is_fresh(imu, now, cfg) else None
        heading_ok = off is not None and abs(off) < cfg.TURN_HANDOFF_DEG
        self._reacquire_run = self._reacquire_run + 1 if lane_ok and heading_ok else 0
        self._wrong_run = self._wrong_run + 1 if lane_ok and off is not None and not heading_ok else 0
        if self._reacquire_run >= cfg.REACQUIRE_FRAMES:
            return State.LANE_FOLLOW
        if self._wrong_run >= cfg.REACQUIRE_FRAMES:
            self._fault = "wrong branch"
            return State.SAFE_STOP
        if self._moving_s > cfg.REACQUIRE_TIMEOUT_S:
            self._fault = "lane not reacquired"
            return State.SAFE_STOP
        return State.REACQUIRE

    def _start_search(self, imu, road_yaw, now):
        # Decision 059: SEARCH starts with the hold, drive_for_state on
        # road_yaw at APPROACH_SPEED, for SEARCH_HOLD_M timed as the left
        # turn's diagonal (_approach_time_s), or SEARCH_HOLD_MAX_S of driving
        # if sooner; with the override on, not capped.
        cfg = self.cfg
        self._enter(State.SEARCH, now)
        hold_s, mps, source = self._approach_time_s(cfg.SEARCH_HOLD_M)
        self._search_hold_s = min(hold_s, cfg.SEARCH_HOLD_MAX_S)
        print(f"SEARCH: lane lost, the road {off_road_deg(imu, road_yaw):+.1f} deg away; holding road_yaw for "
              f"{cfg.SEARCH_HOLD_M:.2f} m ({hold_s:.2f} s at {mps:.3f} m/s per unit, {source}; "
              f"at most {cfg.SEARCH_HOLD_MAX_S:.1f} s)" + (", no cap: override on" if self.override else ""))

    def _search_holding(self):
        return self.state == State.SEARCH and self.search_phase == "hold"

    def _on_search(self, front, side, lane, road_yaw, sign, imu, now):
        # Decisions 049, 059. The hold: a junction pass reached -> as
        # LANE_FOLLOW would (APPROACH, which holds road_yaw on the weak lane,
        # 037); its cap -> stopped, drive_for_state pivots to face road_yaw
        # (turn_steer) until turn_done, then waits. The override switched on
        # in the stopped search holds again. LANE_FOLLOW after REACQUIRE_FRAMES
        # loops in a row with the lane lined up at REACQUIRE_CONF, in any
        # phase; main resets the lane controller on that entry.
        # LANE_SEARCH_TIMEOUT_S of the stopped search (pauses not counted):
        # "lane lost". The IMU is checked fresh and valid before every SEARCH
        # step (_IMU_STEER_STATES).
        cfg = self.cfg
        if self.search_phase == "hold":
            target = self._on_lane_follow(front, side, lane, road_yaw, sign, imu, now)
            if target != State.LANE_FOLLOW:
                print(f"SEARCH: a junction pass while holding road_yaw -> {target.name}")
                return target
            if not self.override and self._moving_s >= self._search_hold_s:
                self._end_search_hold(imu, road_yaw)
        elif self.override:
            self.search_phase = "hold"
            print("SEARCH: override on; holding road_yaw again")
        elif self.search_phase == "pivot" and road_yaw is not None and road_yaw.valid:
            done, self._settled = turn_done(imu.yaw_deg, road_yaw.yaw_deg, imu.yaw_rate_dps,
                                            self._settled, cfg)
            if done:
                self.search_phase = "wait"
                print(f"SEARCH: facing the road at yaw {imu.yaw_deg:+.1f} (road {road_yaw.yaw_deg:+.1f})")
        self._reacquire_run = self._reacquire_run + 1 if lane_lined_up(lane, cfg.REACQUIRE_CONF, cfg) else 0
        if self._reacquire_run >= cfg.REACQUIRE_FRAMES:
            print(f"SEARCH: lane found after {self._moving_s:.1f} s")
            return State.LANE_FOLLOW
        if self.search_phase != "hold" and self._moving_s > self._search_hold_s + cfg.LANE_SEARCH_TIMEOUT_S:
            self._fault = "lane lost"
            return State.SAFE_STOP
        return State.SEARCH

    def _end_search_hold(self, imu, road_yaw):
        # The hold's cap reached without the lane: the stopped search, whose
        # LANE_SEARCH_TIMEOUT_S counts from here.
        cap = "time cap" if self._search_hold_s >= self.cfg.SEARCH_HOLD_MAX_S else "distance cap"
        driven_m = self._moving_s / self._approach_time_s(1.0)[0]
        off = off_road_deg(imu, road_yaw)
        self.search_phase, self._search_hold_s, self._settled = "pivot", self._moving_s, 0
        print(f"SEARCH: hold ended after {self._moving_s:.1f} s, about {driven_m:.2f} m ({cap}); pivoting "
              + (f"{off:+.1f} deg " if off is not None else "") + "to face the road")

    def _end_mat_ahead(self, front):
        # Decision 041: END_FRONT_FRAMES new front frames in a row showing
        # the end mat (FrontResult.end_mat), counted in _END_CHECK_STATES
        # and SEARCH's hold (059) only, and not while pivoting back to the road.
        checked = self.state in _END_CHECK_STATES or self._search_holding()
        if not checked or self.recovering or front is None:
            self._end_front_run = 0
            return False
        if front.seq != self._end_front_seq:
            self._end_front_seq = front.seq
            self._end_front_run = self._end_front_run + 1 if front.end_mat else 0
        return self._end_front_run >= self.cfg.END_FRONT_FRAMES

    def _start_finish(self, road_yaw, now):
        # FINISHED, driving onto the mat on road_yaw; with no road direction
        # anchored this run there is nothing to hold, so stopped at once.
        self._enter(State.FINISHED, now)
        self._finish_stop_s, self._end_grass_seen = None, False
        if road_yaw is None or not road_yaw.valid:
            self.finish_phase = "stopped"
            print("FINISHED: end mat ahead; no road direction to drive onto it by, stopped here")
        else:
            self.finish_phase = "onto_mat"
            print("FINISHED: end mat ahead; driving onto it on road_yaw")

    def _on_finished(self, front, side, lane, road_yaw, sign, imu, now):
        # onto_mat: drive_for_state holds road_yaw at APPROACH_SPEED until
        # the side camera reads the mat beside the robot (_on_end_mat), on
        # for END_EXTRA_M (timed), then stopped; END_ONTO_MAT_MAX_S of
        # driving before the side reads it: "end mat not reached". Stopped:
        # until START or STOP (both -> IDLE).
        if self.finish_phase != "onto_mat":
            return State.FINISHED
        if self._finish_stop_s is None and self._on_end_mat(side, now):
            extra_s, mps, source = self._approach_time_s(self.cfg.END_EXTRA_M)
            self._finish_stop_s = self._moving_s + extra_s
            print(f"FINISHED: side camera on the end mat after {self._moving_s:.1f} s; "
                  f"{self.cfg.END_EXTRA_M:.2f} m more in {extra_s:.2f} s at {mps:.3f} m/s per unit ({source})")
        if self._finish_stop_s is not None:
            if self._moving_s >= self._finish_stop_s:
                self.finish_phase = "stopped"
                print(f"FINISHED: on the end mat after {self._moving_s:.1f} s; course complete")
        elif self._moving_s > self.cfg.END_ONTO_MAT_MAX_S:
            self._fault = "end mat not reached"
            return State.SAFE_STOP
        return State.FINISHED

    def _on_end_mat(self, side, now):
        # END_SIDE_FRAMES new, fresh side frames in a row with the band's
        # road fraction at SIDE_ROAD_MIN_FRAC or more: the mat beside the
        # robot. Counted only once the band has read grass
        # (SIDE_GRASS_MAX_FRAC or less) since the cue: a cue right after a
        # turn comes with the junction's cross road still beside the robot,
        # which reads as road too (decision 061). A stale or missing side
        # frame restarts the count.
        if not is_fresh(side, now, self.cfg) or side.road_frac is None:
            self._end_side_run = 0
            return False
        if side.seq != self._end_side_seq:
            self._end_side_seq = side.seq
            if side.road_frac <= self.cfg.SIDE_GRASS_MAX_FRAC:
                self._end_grass_seen = True
            on_mat = self._end_grass_seen and side.road_frac >= self.cfg.SIDE_ROAD_MIN_FRAC
            self._end_side_run = self._end_side_run + 1 if on_mat else 0
        return self._end_side_run >= self.cfg.END_SIDE_FRAMES

    def _on_safe_stop(self, front, side, lane, road_yaw, sign, imu, now):
        # Leaves only on a manual START (handled in _apply_commands).
        return State.SAFE_STOP

    def _not_built(self, *args):
        raise NotImplementedError(
            f"Behaviour: {self.state.name} is built with the junction work")

    def _enter(self, state, now, reason=None):
        # Records entry time and reason; sets the camera and IMU thread flags.
        # A run starting forgets the zone: main resets the location tracker
        # then, and its jump to CONTINUE is not a zone change to pause for.
        if state in _MOVING_STATES and self.state not in _MOVING_STATES:
            self._zone = None
        self.state = state
        self.state_t = now
        self.stop_reason = reason if state == State.SAFE_STOP else None
        if state != State.TURN:
            self.turn_direction = self.yaw_target_deg = self.turn_phase = self._phase_t = None
            self.turn_heading_deg = self._road_deg = self._diagonal_s = None
            self._settled = 0
        if state != State.FINISHED:
            self.finish_phase = None
        self._end_side_run = 0             # the front count carries across the check states
        if state not in LANE_STATES:
            self.recovering = False        # the pivot back is for lane states only
        self.approach_hold = False         # held for the rest of one APPROACH only
        self.search_phase = "hold" if state == State.SEARCH else None
        self._moving_s, self._reacquire_run, self._wrong_run = 0.0, 0, 0
        if state == State.IDLE:
            self._start_requested = False
        if state in (State.IDLE, State.APPROACH):
            self._stop_done = False        # a new run or a new junction
        if state == State.IDLE:
            self._pass_sign, self._pass_decided = None, False
        if state not in _MOVING_STATES + (State.DECIDE,):   # DECIDE: the Pause zone's stop goes on (057)
            self._pause_until, self.paused = None, False
        if state in (State.LANE_FOLLOW, State.REACQUIRE):
            self._lane_seen_t = now        # fresh grace period on start and after CROSS
        self._set_flag(self.exposure_hold, state != State.LANE_FOLLOW)
        self._set_drift_flag()
        self._set_sign_flag()

    def set_hand_driven(self, on):
        # Called every loop by main: while the robot is driven by hand it is
        # not still, so gyro drift is not measured (it restarts, after
        # IMU_DRIFT_SETTLE_S, once the robot stops).
        if on != self.hand_driven:
            self.hand_driven = on
            self._set_drift_flag()

    def _set_drift_flag(self):
        self._set_flag(self.drift_request, self.state in _STILL_STATES and not self.hand_driven)

    def _set_sign_flag(self):
        # Signs are read all the time in QUIZ_SIGNS, and through a whole
        # intersection quiz run (READ_SIGN starts when the sign leaves the
        # view, so it must be watched from the start); in DRIVE over the
        # reading window of each pass (_reading_signs, decision 024; DRIVE_PAUSED
        # too, 057); never
        # in the other modes (MANUAL_COURSE, LANE_CENTRE: decision 051).
        if self.mode == RunMode.QUIZ_SIGNS:
            on = True
        elif self.mode == RunMode.QUIZ_INTERSECTION:
            on = self.state in _MOVING_STATES
        else:
            on = self.mode in (RunMode.DRIVE, RunMode.DRIVE_PAUSED) and self._reading_signs()
        self._set_flag(self.signs_enabled, on)

    @staticmethod
    def _set_flag(flag, on):
        if flag is None:
            return
        if on:
            flag.set()
        else:
            flag.clear()


def choose_action(sign, stop_done, cfg):
    # Sign -> action. This junction's PAUSE already served -> STRAIGHT (the
    # course's Pause goes straight on after the stop; DECIDE has used the sign
    # up by then, so it comes back as None); no sign -> DEFAULT_ACTION (042).
    if stop_done:
        return Action.STRAIGHT
    if sign == SignType.PAUSE:
        return Action.PAUSE
    if sign in (SignType.LEFT, SignType.RIGHT, SignType.STRAIGHT):
        return Action[sign.name]
    return Action[cfg.DEFAULT_ACTION]

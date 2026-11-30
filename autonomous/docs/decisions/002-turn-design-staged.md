# 002: Turns: IMU baseline first, camera assists after

- **Date:** 2026-11-30
- **Status:** decided
- **Brief:** `docs/course/RS_Week13_turn_service.pdf`

## Decision

Build the turn as a service under the Week 13 contract, in stages:

1. **IMU-guided baseline.** After the position fix, advance by the existing timed
   rule. Pivot to `road_yaw` ± 90° with `turn_steer`, finish under a tolerance and
   settling rule, and hand back to lane following.
2. **Camera assists,** each behind its own config flag, all off by default:
   - (a) Front-camera handoff/confirmation of the outgoing lane (`turn_done`
     already has a `TURN_HANDOFF_DEG` / `TURN_HANDOFF_CONF` path).
   - (b) Side-camera pivot point: start the pivot when the crossing line reaches
     the rear axle (`axle_line_x`). This needs a side-camera ground calibration.
     The timed advance stays as the fallback.
3. Turn an assist on only when the course trials show the baseline needs it.

## Why

- The brief recommends starting from the baseline and adding camera help when
  the evidence supports it, and it asks for evidence comparing the two.
- Heading is already good: `road_yaw` is re-anchored by the front camera on
  every straight. The baseline's weak point is position. With no encoders, the
  timed advance of about 34 cm with ±10% speed error leaves about ±3.5 cm, which
  becomes a sideways error on the new road. The baseline trials measure whether
  lane following recovers from that.
- The assists add failure modes (line not seen, the old lane seen, junctions with
  no road on the right), so each one stays off until it is tested.

Turned down: the IMU baseline only (it leaves no route to a better finish), and
building IMU plus camera together (it gives no baseline evidence and needs more
up-front work).

## Affects

- DESIGN.md gets a "Turn service" section and an implementation plan.
- The behaviour states DECIDE, STOP_HOLD and TURN, `control/turn_controller.py`,
  and the location service's zones as the action-location cue.
- Still open: the GO_STRAIGHT / UNKNOWN mapping and UNKNOWN's fallback policy
  (ask the instructor), and the completion-update rule for the handoff.

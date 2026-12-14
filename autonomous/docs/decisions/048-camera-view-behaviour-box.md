# 048: The CAMERA view shows what the robot is doing

- **Date:** 2026-12-14
- **Status:** decided (the owner's choices on placement and on replay)

## Decision

A behaviour box in the top-left corner of the CAMERA view's front image: the
action (TURN with direction and phase, PAUSE with its countdown, CROSS,
REACQUIRE, RECOVERING TO CENTRE, SAFE STOP and its reason, END MAT / FINISHED)
on the first line, then the zone and s during a pass. FINISHED puts a border
round the image: amber driving onto the mat, green once stopped. The box is
drawn before the vision overlays, so they are drawn over it. Text is built in
`ui/panels.py` and drawn in `ui/overlay.py`; replay draws the same from its
loop log, without new log columns.

## Why

- The final's sheets score robot vision (Stations 3 and 4, the owner); the
  view showed the lane, signs and a lateral / heading / conf strip but not the
  behaviour.
- **Placement:** 251 sign readings from the recordings put the sign box in
  the top-left (median 47-178 x 42-140 display px), and the lane bands fill
  view rows 91-233 of 240, so every place on the image covers something. The
  owner chose top-left with the sign drawn on top: the sign is never hidden;
  a voted sign's label near the top crosses the zone line, both stay readable.
  Turned down: a box above the bottom strip with the lane drawn over it.
- **Replay without new log columns** (the owner's call): replay shows state,
  countdown, stop reason, zone and s; the turn's direction and phase, the
  recovery pivot and the finish phase are on the robot's screen only.
- **Size:** 26 px and 20 px on the 800 x 480 screen; a test checks the widest
  line (every stop reason included) ends left of the side inset.

## Affects

- Code: `ui/overlay.py` (`draw_behaviour`), `ui/panels.py`
  (`behaviour_lines`, `finish_frame`), `ui/screen.py` (`_camera_image`),
  `tools/replay_screen.py` (`_front_image`, `_behaviour_lines`). Uses the
  `UiPacket` fields of decision 045.
- Tests: `test_ui.py` (text per state, border, fit, drawn on the view),
  `test_replay_screen.py` (from the loop log).
- DESIGN.md: Display and operator controls (the behaviour box).

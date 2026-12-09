# 031: Side camera on the new mount: upright in perception, the band's own cut

- **Date:** 2026-12-08
- **Status:** decided (P4; amends 029 and 022)

## Decision

- P4 and its measurements (P4b) come before the December 15 demo, not after
  (owner's call; amends 029). 029's order still holds: edges unmeasured,
  measured with a tape, then `TURN_PIVOT_S_M` on the mat.
- Side frames are turned upright in side perception (`process_side_frame`,
  `SIDE_ROTATE` "ccw"), not in `UsbSource`: recordings keep the webcam's own
  frames, so the December recordings and the test frames replay unchanged.
- `SIDE_SKIRT` (0, 210, 240, 110) and `SIDE_BOX` (0, 150, 240, 40) in upright
  px.
- The band's road cut comes from the band alone (`color.side_v_cut`): Otsu
  when the band is two-toned (class means 70 or more apart), else road only
  if darker than 0.75 x a grass reference carried between frames. The side
  camera no longer uses `ROAD_V_T_MIN`-`ROAD_V_T_MAX`.
- `SIDE_EDGES_M` are None until measured: the side fixes are off, and
  `main.py` says so at start. `mask_green` is removed (the new mount's grass
  fails it on 4 of 6 recordings).

## Why

- The webcam keeps its own auto exposure (manual settings unconfirmed, and it
  doesn't report its auto value): road V 60-133 and grass 155-215 between the
  six new-mount recordings, so no fixed cut works for all of them (a fixed 120
  finds no road at all on two).
- The old cut, Otsu over the whole view, splits the white floor beyond the mat
  from the grass and reads the duller grass as road: false road on the
  straights of 4 of 6 recordings.
- Otsu on the band alone with a fixed cut for a one-tone band still failed on
  one recording, where the bright floor pulls the near grass down to V 140.
  The grass reference follows that.
- With it, all six give one ENTRY and one EXIT and nothing on the straights;
  gaps of 50 and 60 left a false edge on one recording each.
- Turned down: locking the side exposure (needs a start-up search for the
  exposure and bench work first); keeping the whole-view Otsu (false edges,
  only the fix gate between them and s).

## Affects

- `perception/side_surface.py`, `perception/color.py`, `robot_types.SideResult`
  (`grass_v`), `config.py`, `main.py`, `ui/screen.py` (the inset follows the
  view's shape), `tools/replay_screen.py`, `tools/side_fixes.py`,
  `estimation/location.py`, `test_side.py`.
- DESIGN.md: sensor errors, Side camera, location service, functions, the
  configuration table, plan rows P4 and P4b.
- P4b, 2026-12-08: ENTRY -0.258 m, EXIT +0.086 m from placements on tape
  marks (the robot's own estimate on six drives: medians -0.251 / +0.090).
  A continuous taped push gave a short road stretch that matched neither (a
  push past a mark; the dash odometry stops past the centre), so the edges
  come from placements. `TURN_PIVOT_S_M` rechecked with them on two right
  turns: the lane's lateral error at the handoff puts the pivot 0.0 / 1.3 cm
  before the centre (with the old edges 1.4 / 2.5 cm past), so it stays -0.08.
  The left turn's pivot 1 (`TURN_LEFT_PIVOT1_S_M`) can't be tried on the mat.
- The first side frame is taken as grass; a run starts on a straight, so it
  is.

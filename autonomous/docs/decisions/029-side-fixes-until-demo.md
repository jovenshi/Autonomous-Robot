# 029: Side fixes stay on, as they are, until after the demo

- **Date:** 2026-12-08
- **Status:** decided; amended by 031 (P4 and its measurements come before the demo; the order of the three steps stands)

## Decision

- `SIDE_FIXES_ENABLED` stays True with the old mount's `SIDE_EDGES_M` until
  after the December 15 demo. P4 (side camera on the new mount) comes after
  the demo.
- In P4, three steps go together, because each depends on the one before:
  1. the side edges are marked unmeasured (side fixes off);
  2. they are re-measured with a tape (`tools/side_fixes.py --tape`);
  3. `TURN_PIVOT_S_M` is measured again on the mat.

## Why

- The ENTRY and EXIT edges fire at repeatable points on the new mount: 36
  fixes in the December loop logs, 2-9 cm each. Many fall during TURN's
  advance: ENTRY moves s from about -0.21 to -0.25 m.
- The right turn's pivot point (`TURN_PIVOT_S_M` -0.08, decision 018) and the
  left turn's were measured on the mat with these fixes running.
- Turning them off moves every right pivot about 4-5 cm earlier, so the turns
  would need measuring again a week before the demo, for no gain at the demo.

## Affects

- BUILD_STATUS row 1; DESIGN.md: location service (side edges) and the side
  camera.
- New-mount facts for P4, from the recordings: the robot's forward direction
  is up the side image; a part of the robot (a blue block today; its colour
  may change) and a cable fill the left of the frame; a light area beyond the
  mat shows at the right.

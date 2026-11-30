# 013: Dead code and duplicates removed in their own PR first

- **Date:** 2026-11-30
- **Status:** decided (branch order: 015)

## Decision

- A small PR of its own, before the turn work, removes the approved list:
  the side-lane fusion leftovers (`side_to_axle`, `_usable_side`, `_cam_gap`,
  the side branch of `fuse_lane`; `SideLaneObs`, `SideResult.side`,
  `LaneEstimate.cam_gap_m`, `LocationEvidence.side_surface`,
  `HealthWarning.CAMS_DISAGREE`, `LocationObs.sign_read_ready`;
  `_cams_disagree`; the "cam gap" row; `draw_side_overlay`; config
  `SIDE_ROWS`, `SIDE_ROAD_ON_LEFT`, `SIDE_TARGET_PX`, `SIDE_M_PER_PX`,
  `SIDE_GREEN_MIN_FRAC`, `CAM_GAP_WARN_M`, `FUSE_GAP_MIN_CONF`,
  `ADVANCE_AFTER_OPENING_S`) and merges the duplicates (`LANE_STATES`, the
  (IDLE, SAFE_STOP) tuple, the sign-model loader, `read_loop_log`).
- Kept: `Surface.YELLOW` (assist (b) needs the side camera to see the yellow
  crossing line, 002), `SIDE_CAM_X_M`, `pause_point_ready`, `JUNCTION_CORNER_M`.
- New test: existing loop logs and recordings still load after the removals
  (replay, `steer_report` latency).
- The branch starts from `main` once PR #6 and the `quiz3` follow-up PR (015)
  are merged, so the PR holds only the cleanup. `turn-and-side-cam` (docs only)
  merges separately (015).

## Why

The dropped side-lane fusion is still wired through the types, fusion, health,
display and config. Removing it first keeps the turn PRs small and stops new
code from building on it.

## Affects

- BUILD_STATUS rows 10-13 and 26-36.

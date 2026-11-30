# 001: Side camera on the back-right of the battery

- **Date:** 2026-11-30
- **Status:** decided (camera is built in this position)

## Decision

The USB side camera sits on the back-right of the battery, facing straight out to
the right and tilted about 40° down. Approximate lens position:

- about 15.6 cm above the mat
- about 8 cm right of the robot centreline
- about 4 cm ahead of the rear axle (`SIDE_CAM_X_M` ≈ +0.04 m, still to measure)

The camera is mounted on its side (rotated 90°). The robot's side skirt fills
roughly the left 25% of the raw image.

## Why

Compared against a low mount (5 cm up, 30°) and a high mount behind the front
camera (25.5 cm up, 45°), by ray-cast renderings, assuming a 60° × 47° field of view.

- The pivot point is the rear axle, so the camera sits as close to it as the
  battery allows. The axle then lands near the middle of the image, where
  measurement is most accurate.
- From here it sees the junction opening about 18 cm ahead. The front camera
  already gives the early warning.
- It can track the crossing road's yellow line up to the axle, which can replace
  the timed advance before a pivot. That is about ±1–2 cm instead of about ±3.5 cm.
- It is short, rigid and hidden, and focuses at about 25 cm.
- 40° keeps the top of the image within about 60 cm, so it is less likely to
  catch neighbouring roads or glare. Anything from 38° to 42° works.

## Affects

- The side camera no longer sees the road edge on a straight, so it does no
  lateral steering. Steering stays on the front camera and IMU. The design's side
  lane fusion (`SideBias`, `LaneFilter` side corrections, side lateral calibration)
  is dropped.
- Side camera jobs: the junction opening (road/grass), the CROSS exit (grass
  returns), and later the pivot point (`axle_line_x`, see 002).
- Code: rotate the frame once, exclude the skirt region from masks and brightness,
  and move `SIDE_BOX`. `SIDE_EDGES_M`, `SIDE_CAM_X_M` and `SIDE_FIX_GATE_M` need
  re-measuring.
- To check: the right drive wheel may show near the rear edge of the view. Keep
  `SIDE_BOX` clear of it.

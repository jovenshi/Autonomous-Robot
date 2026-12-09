"""Side camera: the road fraction across SIDE_BOX (docs/DESIGN.md, Side camera).

The side camera looks out to the right of the robot. It is mounted on its
side, so each frame is first turned upright (SIDE_ROTATE): ahead on the
left, the near ground at the bottom, where the robot's own parts fill
SIDE_SKIRT (greyed on the view, never road). SIDE_BOX is a band through the
grass along the robot. Coming into the junction the cross road slides into
the band from the left and its road fraction ramps up; past the cross road
the far side's grass follows it and the fraction falls back;
estimation/location.py turns where it crosses SIDE_EDGE_FRAC into position
fixes (SIDE_EDGES_M). The band's road cut follows the webcam's own auto
exposure (color.side_v_cut), with a grass reference carried from frame to
frame. For the display and the log the band is also classed: ROAD at
SIDE_ROAD_MIN_FRAC or more road, GRASS at SIDE_GRASS_MAX_FRAC or less,
mixed in between.

axle_line_x: the cross road's yellow line, through the side ground fit
(SIDE_GROUND_H), in metres ahead of the rear axle; turn assist (b) starts
the pivot when it reaches 0. The line's dashes (colour.mask_side_yellow)
are mapped to the ground, the straight line through the most of them is
found, and the reading is their mean forward distance. Not the line read
at lateral 0: the ground fit bends near the right edge of the view (where
the line is as it reaches the axle), and carrying that tilt 0.3-0.7 m in to
the robot's centre missed the tape by 1.2 cm (decision 034). So the robot is
taken as square to the cross road: 1 degree off moves the reading about
8 mm. None when there is no fit, too few dashes are in line (away from
junctions) or the line is tilted (the robot pivoting).

process_side_frame is the side camera thread's entry point.
"""
import itertools

import cv2
import numpy as np

from perception.color import make_side_masks, mask_side_yellow
from robot_types import Annotation, AnnotationKind, SideResult, Surface

_ROTATIONS = {"cw": cv2.ROTATE_90_CLOCKWISE, "ccw": cv2.ROTATE_90_COUNTERCLOCKWISE}


def classify_surface(road_mask, cfg):
    # (Surface or None, road fraction) inside SIDE_BOX.
    x, y, w, h = cfg.SIDE_BOX
    frac = np.count_nonzero(road_mask[y:y + h, x:x + w]) / float(w * h)
    if frac >= cfg.SIDE_ROAD_MIN_FRAC:
        return Surface.ROAD, frac
    if frac <= cfg.SIDE_GRASS_MAX_FRAC:
        return Surface.GRASS, frac
    return None, frac


def upright(image, cfg):
    # The webcam's frame turned upright (SIDE_ROTATE None: as it is).
    rotation = _ROTATIONS.get(cfg.SIDE_ROTATE)
    return image if rotation is None else cv2.rotate(image, rotation)


def process_side_frame(frame, cfg, grass_v=None):
    # One side frame -> SideResult with the band's road fraction and class,
    # the grass reference for the next frame (pass the last result's
    # grass_v) and, for the display, the upright view with the skirt greyed,
    # the band and its label.
    image = upright(frame.image, cfg)
    road, mean_v, grass_v = make_side_masks(image, cfg, grass_v)
    surface, frac = classify_surface(road, cfg)
    line_x, line_notes = axle_line_x(image, cfg)
    return SideResult(view=_grey_skirt(image, cfg), mean_v=mean_v, t=frame.t, seq=frame.seq,
                      surface=surface, annotations=_box_notes(surface, frac, cfg) + line_notes,
                      road_frac=frac, grass_v=grass_v, axle_line_x_m=line_x)


def axle_line_x(image, cfg):
    # The upright side frame -> (m ahead of the rear axle or None, annotations:
    # the dashes used and the reading).
    if cfg.SIDE_GROUND_H is None:
        return None, ()
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = mask_side_yellow(hsv, cfg)
    x, y, w, h = cfg.SIDE_SKIRT
    mask[y:y + h, x:x + w] = 0
    ground, px = side_dashes(mask, cfg)
    line_x, used = fit_axle_line(ground, cfg)
    if line_x is None:
        return None, ()
    notes = tuple(Annotation(AnnotationKind.POINT, (tuple(p),), "", cfg.SIDE_LINE_COLOUR, "side")
                  for p in px[used])
    label = Annotation(AnnotationKind.TEXT, ((4, 16),), f"line {line_x * 100:+.1f} cm",
                       cfg.SIDE_LINE_COLOUR, "side")
    return line_x, notes + (label,)


def side_dashes(mask, cfg):
    # Dash blobs of the mask -> ((N, 2) ground centres (forward_m, lateral_m),
    # (N, 2) pixel centres): blobs whose centre is SIDE_AXLE_BAND_M out and
    # whose length across the robot (along the cross line) is DASH_LEN_MIN_M
    # to DASH_LEN_MAX_M.
    count, labels = cv2.connectedComponents(mask)
    ys, xs = np.nonzero(labels)
    if count < 2:
        return np.empty((0, 2)), np.empty((0, 2))
    pts = np.stack([xs, ys], axis=1).astype(np.float64).reshape(-1, 1, 2)
    on_ground = cv2.perspectiveTransform(pts, np.asarray(cfg.SIDE_GROUND_H, np.float64)).reshape(-1, 2)
    blob = labels[ys, xs]
    ground, px = [], []
    near, far = cfg.SIDE_AXLE_BAND_M
    for k in range(1, count):
        part = on_ground[blob == k]
        centre = part.mean(axis=0)
        length = np.ptp(part[:, 1])
        if near <= centre[1] <= far and cfg.DASH_LEN_MIN_M <= length <= cfg.DASH_LEN_MAX_M:
            ground.append(centre)
            px.append((xs[blob == k].mean(), ys[blob == k].mean()))
    return np.reshape(ground, (-1, 2)), np.reshape(px, (-1, 2))


def fit_axle_line(ground, cfg):
    # Ground dash centres -> (their mean forward or None, bool mask of the
    # dashes used). Every pair of dashes further apart than a dash is long
    # proposes a line; the one with the most distinct dashes within
    # SIDE_LINE_FIT_TOL_M (ties: the smaller summed miss) wins; the reading
    # is the mean forward of its dashes. None when the line through them is
    # more than SIDE_LINE_MAX_TILT_DEG off square (the robot pivoting): the
    # mean is only right with the robot square to the cross road.
    used = np.zeros(len(ground), bool)
    if len(ground) < cfg.SIDE_LINE_MIN_DASHES:
        return None, used
    forward, lateral = ground[:, 0], ground[:, 1]
    best = None
    for i, j in itertools.combinations(range(len(ground)), 2):
        if abs(lateral[j] - lateral[i]) < cfg.DASH_LEN_MAX_M:
            continue   # two pieces of one dash
        slope = (forward[j] - forward[i]) / (lateral[j] - lateral[i])
        miss = np.abs(forward - (forward[i] + slope * (lateral - lateral[i])))
        on = miss <= cfg.SIDE_LINE_FIT_TOL_M
        key = (_distinct(lateral[on], cfg.DASH_LEN_MAX_M), -miss[on].sum())
        if best is None or key > best[0]:
            best = (key, on)
    if best is None or best[0][0] < cfg.SIDE_LINE_MIN_DASHES:   # distinct dashes
        return None, used
    used = best[1]
    slope = np.polyfit(lateral[used], forward[used], 1)[0]
    if abs(np.degrees(np.arctan(slope))) > cfg.SIDE_LINE_MAX_TILT_DEG:
        return None, np.zeros(len(ground), bool)
    return float(forward[used].mean()), used


def _distinct(lateral, apart):
    # How many of these points along a line are at least apart from the last
    # one counted: dashes repeat every 0.115 m, so blobs closer than a dash
    # is long (pale grass specks along a grass edge, pieces of one dash) are
    # not separate dashes.
    count, last = 0, None
    for value in np.sort(lateral):
        if last is None or value - last >= apart:
            count, last = count + 1, value
    return count


def _grey_skirt(image, cfg):
    # A copy of the view with SIDE_SKIRT in grey: the robot's own parts.
    view = image.copy()
    x, y, w, h = cfg.SIDE_SKIRT
    part = view[y:y + h, x:x + w]
    view[y:y + h, x:x + w] = cv2.cvtColor(cv2.cvtColor(part, cv2.COLOR_BGR2GRAY), cv2.COLOR_GRAY2BGR)
    return view


def _box_notes(surface, frac, cfg):
    # SIDE_BOX in the surface's colour, and "road 0.85" under it.
    x, y, w, h = cfg.SIDE_BOX
    colour = {Surface.ROAD: cfg.SIDE_ROAD_COLOUR, Surface.GRASS: cfg.SIDE_GRASS_COLOUR}.get(
        surface, cfg.SIDE_MIXED_COLOUR)
    label = f"{surface.name.lower() if surface else 'mixed'} {frac:.2f}"
    return (Annotation(AnnotationKind.RECT, ((x, y), (x + w, y + h)), "", colour, "side"),
            Annotation(AnnotationKind.TEXT, ((x, y + h + 16),), label, colour, "side"))

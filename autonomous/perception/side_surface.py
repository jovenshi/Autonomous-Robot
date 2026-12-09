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

process_side_frame is the side camera thread's entry point.
"""
import cv2
import numpy as np

from perception.color import make_side_masks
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
    return SideResult(view=_grey_skirt(image, cfg), mean_v=mean_v, t=frame.t, seq=frame.seq,
                      surface=surface, annotations=_box_notes(surface, frac, cfg),
                      road_frac=frac, grass_v=grass_v)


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

"""Compare road dark-cut limits on recordings and the seam frames.

    python -m tools.compare_cuts recordings/run_A recordings/run_B

For each recording and each cut (fixed 146, raw Otsu 0-255, and the
ROAD_V_T_MIN-ROAD_V_T_MAX clamp in config.py): frames, lane found, lane
conf p10 / p50 over the frames with a lane, and the frames with a crossing
cue and with a flare cue, run through the front pipeline as the robot does.
Then the false junction cues on the test/data/seam/ frames for each cut.
Prints only; writes nothing. Used to recheck the clamp on new recordings
(decisions 022, 023).
"""
import argparse
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config  # noqa: E402
from perception.front_lane import LaneTracker  # noqa: E402
from perception.pipeline import process_front_frame  # noqa: E402
from robot_types import Frame  # noqa: E402
from tools.recording import iter_frames  # noqa: E402
from tools.tune_colors import config_with  # noqa: E402

SEAM_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                        "test", "data", "seam")


def cuts(cfg):
    # Name -> (ROAD_V_T_MIN, ROAD_V_T_MAX) for each cut compared.
    clamp = (cfg.ROAD_V_T_MIN, cfg.ROAD_V_T_MAX)
    return {"fixed 146": (146, 146), "raw 0-255": (0, 255), f"clamp {clamp[0]}-{clamp[1]}": clamp}


def recording_stats(rec, cfg):
    # {frames, found, conf_p10, conf_p50, cross, flare} over one recording.
    tracker, found, conf, cross, flare = LaneTracker(), [], [], 0, 0
    for frame in iter_frames(rec, skip_missing=True):
        r = process_front_frame(frame, False, cfg, tracker)
        found.append(r.lane.lateral_m is not None)
        if found[-1]:
            conf.append(r.lane.conf)
        cross += r.location.crossing_dist_m is not None
        flare += r.location.flare_dist_m is not None
    p10, p50 = np.percentile(conf, [10, 50]) if conf else (float("nan"), float("nan"))
    return {"frames": len(found), "found": float(np.mean(found)) if found else 0.0,
            "conf_p10": float(p10), "conf_p50": float(p50), "cross": cross, "flare": flare}


def seam_false_cues(cfg, seam_dir=SEAM_DIR):
    # Names of the seam frames (straights, no junction) with a crossing or flare cue.
    bad = []
    for name in sorted(os.listdir(seam_dir)):
        img = cv2.imread(os.path.join(seam_dir, name), cv2.IMREAD_COLOR)
        loc = process_front_frame(Frame(img, 0.0, 1, "front"), False, cfg).location
        if loc.crossing_dist_m is not None or loc.flare_dist_m is not None:
            bad.append(name)
    return bad


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("recordings", nargs="*", help="recording folders (front camera)")
    args = p.parse_args(argv)
    cfgs = {name: config_with({"ROAD_V_T_MIN": lo, "ROAD_V_T_MAX": hi})
            for name, (lo, hi) in cuts(config).items()}
    print(f"{'recording':<34}{'cut':<14}{'frames':>7}{'found':>7}{'conf p10':>9}{'p50':>6}"
          f"{'cross':>6}{'flare':>6}")
    for rec in args.recordings:
        for name, cfg in cfgs.items():
            s = recording_stats(rec, cfg)
            print(f"{os.path.basename(os.path.normpath(rec)):<34}{name:<14}{s['frames']:>7}"
                  f"{s['found']:>7.0%}{s['conf_p10']:>9.2f}{s['conf_p50']:>6.2f}"
                  f"{s['cross']:>6}{s['flare']:>6}")
    n = len(os.listdir(SEAM_DIR))
    print(f"\nFalse junction cues on the {n} test/data/seam/ frames:")
    for name, cfg in cfgs.items():
        bad = seam_false_cues(cfg)
        print(f"  {name:<14}{len(bad)}  {', '.join(bad)}")


if __name__ == "__main__":
    main()

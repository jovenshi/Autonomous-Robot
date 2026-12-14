"""Compare lane-following runs from loop logs (loop_log.py).

Run from the autonomous/ folder, with one or more logs:
    python -m tools.weave_report logs/run_20261011_150000.csv logs/run_20261011_151500.csv

One line per log, from LANE_FOLLOW rows only:
    the gains from the log's first line,
    lateral error RMS and peak (mm),
    heading error RMS (deg),
    steer sign changes per second (weaving),
    the angle off road_yaw (yaw_off_road_deg): median, 99th percentile and
    largest of its size, and the share of rows past RECOVER_DEG (logs
    from before the column show --).
Rows with no lateral (or heading) measurement are left out of that average.
Time and sign changes count only between consecutive LANE_FOLLOW rows, so a
stop in the middle of a log adds neither.

Typical use: one run with the current KD_YAW, one with KD_YAW = 0 in
config.py, same course and speed; less weaving shows as fewer sign changes
per second and a smaller lateral RMS.

Measurement 2 (decision 049): drive a few laps in DRIVE, then run this on
the logs. The off-road numbers are how far the robot's heading swings on
straights with nothing wrong; RECOVER_DEG must sit above their largest
(DESIGN.md, Assumptions and open questions).
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))

import config  # noqa: E402
from loop_log import read_loop_log  # noqa: E402


def read_log(path):
    # -> (gains dict from the '# NAME=value ...' line, list of row dicts
    # from loop_log.read_loop_log)
    with open(path, newline="") as f:
        first = f.readline()
    gains = dict(item.split("=", 1) for item in first[1:].split()) if first.startswith("#") else {}
    return gains, read_loop_log(path)


def lane_follow_segments(rows):
    # Runs of consecutive LANE_FOLLOW rows.
    segments, current = [], []
    for row in rows:
        if row["state"] == "LANE_FOLLOW":
            current.append(row)
        elif current:
            segments.append(current)
            current = []
    if current:
        segments.append(current)
    return segments


def summarize(rows):
    # Weaving numbers for the LANE_FOLLOW rows of one log; None where there
    # is nothing to measure.
    segments = lane_follow_segments(rows)
    follow = [row for seg in segments for row in seg]
    lateral = _values(follow, "lateral_err_m")
    heading = _values(follow, "heading_err_rad")
    seconds = sum(float(seg[-1]["t"]) - float(seg[0]["t"]) for seg in segments)
    flips = sum(_sign_changes(_values(seg, "steer")) for seg in segments)
    off = sorted(abs(v) for v in _values(follow, "yaw_off_road_deg"))
    return {
        "rows": len(follow),
        "seconds": seconds,
        "lat_rms_mm": _rms(lateral, 1000.0),
        "lat_peak_mm": max(abs(x) for x in lateral) * 1000.0 if lateral else None,
        "head_rms_deg": _rms(heading, math.degrees(1.0)),
        "flips_per_s": flips / seconds if seconds > 0 else None,
        "off_p50_deg": off[len(off) // 2] if off else None,
        "off_p99_deg": off[int(0.99 * (len(off) - 1))] if off else None,
        "off_max_deg": off[-1] if off else None,
        "off_past_recover": sum(v > config.RECOVER_DEG for v in off) / len(off) if off else None,
    }


def format_line(name, gains, s):
    gain_text = " ".join(f"{k}={v}" for k, v in gains.items())
    return (f"{name}  {gain_text}  rows {s['rows']}  {s['seconds']:.1f} s  "
            f"lat rms {_fmt(s['lat_rms_mm'], 1)} peak {_fmt(s['lat_peak_mm'], 1)} mm  "
            f"head rms {_fmt(s['head_rms_deg'], 2)} deg  "
            f"steer flips {_fmt(s['flips_per_s'], 2)}/s  "
            f"off road |deg| p50 {_fmt(s['off_p50_deg'], 1)} p99 {_fmt(s['off_p99_deg'], 1)} "
            f"max {_fmt(s['off_max_deg'], 1)}, past RECOVER_DEG {_fmt(s['off_past_recover'], 3)}")


def _values(rows, column):
    # A column missing from the row (a log from before it) counts as empty.
    return [float(row[column]) for row in rows if row.get(column, "") not in ("", None)]


def _rms(values, scale):
    if not values:
        return None
    return math.sqrt(sum(v * v for v in values) / len(values)) * scale


def _sign_changes(values):
    # Zeros carry no sign and are skipped.
    signs = [v > 0 for v in values if v != 0]
    return sum(a != b for a, b in zip(signs, signs[1:]))


def _fmt(x, digits):
    return "--" if x is None else f"{x:.{digits}f}"


def main():
    p = argparse.ArgumentParser(description="Weaving summary per loop log (LANE_FOLLOW rows).")
    p.add_argument("logs", nargs="+", help="CSV files written by loop_log.py")
    for path in p.parse_args().logs:
        gains, rows = read_log(path)
        print(format_line(os.path.basename(path), gains, summarize(rows)))


if __name__ == "__main__":
    main()

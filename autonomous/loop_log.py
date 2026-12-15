"""Per-loop CSV log, for comparing tuning runs (e.g. KD_YAW on vs off).

One file per run in LOOP_LOG_DIR, named by start time. Line 1 is a comment
with the gains in use and, when the front camera locked its exposure, the
lock's values (lock_exposure_us=..., lock_colour_gains=red/blue, ...: see
hal/exposure.py), line 2 the column names, then one row per control
loop. Rows go through Python's file buffer with no flush per row, so the
control loop never waits on the SD card; close() (called by shutdown)
flushes the rest.

An empty cell means "not measured this loop". yaw_deg and yaw_rate_dps come
from the fresh IMU sample (empty when missing or stale); the controller used
yaw_rate_dps for damping only when imu_valid is 1. mode is the RunMode;
zone, s (m from the junction centre, negative before) and loc_source come
from the LocationObs, empty with no junction pass under way; sign is the
voted sign; side_surface is the side camera's class of SIDE_BOX (ROAD,
GRASS, empty when mixed or no side camera); side_edge and side_err_m are
the side camera's latest edge this pass (ENTRY, EXIT) and, there, its s
minus the estimate's (+ = the estimate was behind), empty until one.
stop_reason is why the robot is in SAFE_STOP (Behaviour.stop_reason), empty
in every other state. axle_line_x_m is the side camera's cross road line ahead
of the rear axle (m, assist (b)), empty when not seen. yaw_off_road_deg is the
IMU's yaw minus road_yaw (deg, + = the robot points left of the road), empty
without a fresh, valid IMU or an anchored road_yaw; both are the IMU's
unwrapped degrees, so it needs no wrapping (decision 049: its spread on
straights sets RECOVER_DEG). In SEARCH (decision 059) speed > 0 is the
hold on road_yaw; speed 0 with a steer is the pivot to face it, 0 and 0 the
wait. override is 1 while the operator's override is on.

read_loop_log reads them back; tools/weave_report.py reads them too.
"""
import csv
import datetime
import os

from hal.exposure import lock_text

COLUMNS = ("t", "state", "lateral_err_m", "heading_err_rad", "lane_conf",
           "yaw_deg", "yaw_rate_dps", "imu_valid", "steer", "speed",
           "mode", "zone", "s", "loc_source", "sign", "side_surface", "side_edge", "side_err_m",
           "stop_reason", "reacquire_s", "axle_line_x_m", "yaw_off_road_deg", "override")
GAINS = ("KD_YAW", "KP_LAT", "KH", "CRUISE_SPEED")


def gains_line(cfg, lock=None):
    # "# KD_YAW=0.004 KP_LAT=4.0 KH=0.8 CRUISE_SPEED=0.7", then lock (the
    # front ExposureControl.lock_info, or None) as lock_<key>=<value> items.
    line = "# " + " ".join(f"{name}={getattr(cfg, name)}" for name in GAINS)
    return line + (" " + lock_text(lock, "lock_") if lock else "")


def read_loop_log(path, t0=float("-inf"), t1=float("inf")):
    # A loop log's rows from t0 to t1 as dicts (t as float, the other cells
    # as text), '#' lines skipped. Rows without a readable time are skipped
    # and counted in a printed note, so a corrupt log is noticed.
    with open(path, newline="") as f:
        rows = list(csv.DictReader(line for line in f if not line.startswith("#")))
    out = []
    unreadable = 0
    for row in rows:
        try:
            row["t"] = float(row["t"])
        except (KeyError, TypeError, ValueError):
            unreadable += 1
            continue
        if t0 <= row["t"] <= t1:
            out.append(row)
    if unreadable:
        print(f"{path}: skipped {unreadable} rows without a readable time")
    return out


class LoopLog:
    def __init__(self, directory, cfg, start=None, lock=None):
        # start: datetime used for the file name; now by default.
        # lock: the front camera's ExposureControl.lock_info, or None.
        start = start or datetime.datetime.now()
        os.makedirs(directory, exist_ok=True)
        self.path = os.path.join(directory, start.strftime("run_%Y%m%d_%H%M%S.csv"))
        self._file = open(self.path, "w", newline="")
        self._file.write(gains_line(cfg, lock) + "\n")
        self._writer = csv.writer(self._file)
        self._writer.writerow(COLUMNS)

    def write(self, now, state, lane, imu, drive, mode=None, location=None, vote=None,
              side_surface=None, stop_reason=None, reacquire_s=None, axle_line_x_m=None,
              yaw_off_road_deg=None, override=False):
        # lane: LaneEstimate; imu: fresh ImuSample or None; drive: DriveCmd;
        # mode: RunMode; location: LocationObs or None; vote: SignVote or None;
        # side_surface: Surface or None; stop_reason: SAFE_STOP's reason or None;
        # reacquire_s: driving time so far in REACQUIRE (its last value on the
        # loop that ends it), or None; axle_line_x_m: the side camera's
        # cross road line ahead of the rear axle (m), or None;
        # yaw_off_road_deg: IMU yaw minus road_yaw (deg), or None; override:
        # the operator's override on (decision 059).
        self._writer.writerow((
            f"{now:.4f}", state.name,
            _cell(lane.lateral_err_m), _cell(lane.heading_err_rad), _cell(lane.conf),
            _cell(imu.yaw_deg if imu is not None else None),
            _cell(imu.yaw_rate_dps if imu is not None else None),
            int(imu is not None and imu.valid),
            _cell(drive.steer), _cell(drive.speed),
            *_quiz_cells(mode, location, vote),
            side_surface.name if side_surface is not None else "",
            *_side_cells(location),
            stop_reason or "",
            _cell(reacquire_s),
            _cell(axle_line_x_m),
            _cell(yaw_off_road_deg),
            int(override),
        ))

    def close(self):
        # Flushes and closes; safe to call twice.
        if self._file is not None:
            self._file.close()
            self._file = None


def _quiz_cells(mode, location, vote):
    # mode, zone, s, loc_source, sign
    in_pass = location is not None and location.dist_to_centre_m is not None
    return (mode.name if mode is not None else "",
            location.zone.name if in_pass else "",
            _cell(-location.dist_to_centre_m) if in_pass else "",
            location.source if in_pass else "",
            vote.sign.name if vote is not None else "")


def _side_cells(location):
    # side_edge, side_err_m
    if location is None or location.dist_to_centre_m is None or not location.side_edge:
        return "", ""
    return location.side_edge, _cell(location.side_error_m)


def _cell(x):
    return "" if x is None else f"{x:.6g}"

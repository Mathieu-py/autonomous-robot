"""How late /scan's stamps are against when the scans were taken, from a
recording with turns in it: on each turn, every scan's heading from the
first's, by fitting each scan's points onto the next's, against the EKF's
heading at the scans' stamps moved by a trial offset. The best-fitting offset
is how much later than its stamp a scan was taken: 75-85 ms on 7-8 December
2026's tours, which scan_restamp.py now adds, so it should read about 0.

Usage (ROS 2 sourced):
  python3 tools/scan_lag.py <bag dir> [...]
"""
import math
import os
import sys

import numpy as np

from standing_drift import read_bag, rigid_fit

TURN_RADPS = 0.3  # turning faster than this ...
MIN_TURN_S = 1.0  # ... for longer than this is a turn
MARGIN_S = 0.5  # of scans either side of it
MIN_SCANS = 10
MIN_TURN_DEG = 45  # smaller turns barely tell offsets apart
OFFSETS_S = np.arange(-0.2, 0.2001, 0.005)


def turning_spans(track):
    """Each turn in a track of (stamp, x, y, yaw) rows, as (start_s, end_s)
    widened by MARGIN_S."""
    stamps, yaw = track[:, 0], np.unwrap(track[:, 3])
    is_turning = np.abs(np.gradient(yaw, stamps)) > TURN_RADPS
    changes = np.flatnonzero(np.diff(is_turning.astype(int))) + 1
    bounds = np.r_[0, changes, len(is_turning)]
    return [(stamps[first] - MARGIN_S, stamps[end - 1] + MARGIN_S)
            for first, end in zip(bounds, bounds[1:])
            if is_turning[first] and stamps[end - 1] - stamps[first] > MIN_TURN_S]


def scan_headings(scans, track):
    """Each scan's heading from the first's, adding up the turns that fit
    each scan's points onto the next's, each fit starting from the EKF's."""
    stamps, yaw = track[:, 0], np.unwrap(track[:, 3])
    headings = [0.0]
    for (stamp_a, points_a), (stamp_b, points_b) in zip(scans, scans[1:]):
        ekf_turn = np.interp(stamp_b, stamps, yaw) - np.interp(stamp_a, stamps, yaw)
        # The room turns the other way, seen from the scanner.
        room_turn, _ = rigid_fit(points_a, points_b, -ekf_turn)
        headings.append(headings[-1] - room_turn)
    return np.array(headings)


def best_offset_s(scan_stamps, headings, track):
    """The offset that best lines the scans' headings up with the EKF's at
    each scan's stamp plus the offset, both from the first scan's."""
    stamps, yaw = track[:, 0], np.unwrap(track[:, 3])

    def misfit(offset_s):
        ekf = np.interp(scan_stamps + offset_s, stamps, yaw)
        return np.std(headings - (ekf - ekf[0]))

    return float(min(OFFSETS_S, key=misfit))


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    for bag in sys.argv[1:]:
        _, _, scans, track = read_bag(bag)
        if not scans or not len(track):
            sys.exit(f"No /scan or odom -> base_link in {bag}")
        offsets_s = []
        for start_s, end_s in turning_spans(track):
            turn_scans = [(t, p) for t, p in scans if start_s <= t <= end_s]
            if len(turn_scans) < MIN_SCANS:
                continue
            headings = scan_headings(turn_scans, track)
            turn_deg = math.degrees(headings[-1])
            if abs(turn_deg) < MIN_TURN_DEG:
                continue
            offset_s = best_offset_s(np.array([t for t, _ in turn_scans]), headings, track)
            offsets_s.append(offset_s)
            print(f"  a {turn_deg:+.0f} deg turn over {end_s - start_s:.1f} s: "
                  f"scans {1000 * offset_s:+.0f} ms after their stamps")
        if offsets_s:
            print(f"{os.path.basename(os.path.normpath(bag))}: median "
                  f"{1000 * np.median(offsets_s):+.0f} ms over {len(offsets_s)} turns")
        else:
            print(f"{os.path.basename(os.path.normpath(bag))}: no turns of "
                  f"{MIN_TURN_DEG} degrees or more")


if __name__ == "__main__":
    main()

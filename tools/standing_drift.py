"""How far the odom pose moved while the robot stood at each goal of a tour
by our follower, against how far the scans say it really moved: a pose that
moves under a still robot shifts where localization thinks it is.

Usage (ROS 2 sourced):
  python3 tools/standing_drift.py <bag dir> [replay csv ...]

Each stand runs from SETTLE_S after the follower's "At the goal" until its
next "Following a path", or the end of the recording. The recorded pose is
odom -> base_link from /tf; each replay CSV, written by
`ros2 run robot_ekf ekf_replay <bag dir>`, adds that EKF's pose. All times
are the robot's: header stamps and the follower's log.
"""
import math
import os
import sys

import numpy as np

from bag_reader import bag_messages, header_stamp_s
from end_pose_errors import replay_poses
from odom_drive import yaw_from_quaternion

SETTLE_S = 0.6  # the robot rocks for about 0.3 s after its last turn
LEAVE_S = 0.1  # before the next path, ahead of the robot moving off
SCANS_S = 0.5  # of scans at each end of a stand, for the fit
MAX_RANGE_M = 4.0  # farther, the walls' points are sparse
FIT_MAX_ROUNDS = 40
FIT_KEEP_PERCENT = 80  # of the closest pairs, so what only one scan saw is left out
FIT_SETTLED_M = 1e-5  # a round that moves the points less has converged
NORMAL_POINTS = 6  # nearest points, the point itself included, to fit a wall to


def standing_spans(arrived_s, left_s, end_s):
    """(start, end) of each stand: from SETTLE_S after an arrival until
    LEAVE_S before the next departure, or end_s; stands too short to fit two
    sets of scans are left out."""
    spans = []
    for arrival_s in arrived_s:
        start_s = arrival_s + SETTLE_S
        stop_s = min([s - LEAVE_S for s in left_s if s > arrival_s] + [end_s])
        if stop_s - start_s >= 2 * SCANS_S:
            spans.append((start_s, stop_s))
    return spans


def scan_points(scan):
    """The scan's points, (x, y) in the scanner's frame."""
    ranges = np.asarray(scan.ranges, dtype=float)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    with np.errstate(invalid="ignore"):
        valid = (np.isfinite(ranges) & (ranges > scan.range_min)
                 & (ranges < MAX_RANGE_M))
    return np.column_stack([ranges[valid] * np.cos(angles[valid]),
                            ranges[valid] * np.sin(angles[valid])])


def squared_distances(points, reference):
    """Every point's squared distance to every reference point."""
    # |p - r|^2 = |p|^2 - 2 p.r + |r|^2, as one matrix product.
    return ((points ** 2).sum(axis=1)[:, None] - 2 * points @ reference.T
            + (reference ** 2).sum(axis=1)[None, :])


def nearest(points, reference):
    """Each point's distance to its nearest reference point, and that
    point's index."""
    indices = np.argmin(squared_distances(points, reference), axis=1)
    return np.hypot(*(points - reference[indices]).T), indices


def wall_normals(points):
    """Each point's normal: across the line that best fits it and its
    nearest points, mostly a wall's."""
    closest = np.argpartition(squared_distances(points, points),
                              NORMAL_POINTS, axis=1)[:, :NORMAL_POINTS]
    around = points[closest] - points[closest].mean(axis=1, keepdims=True)
    spread = np.einsum("nki,nkj->nij", around, around)
    return np.linalg.eigh(spread)[1][:, :, 0]  # across the least spread


def line_fit_step(points, targets, normals):
    """The small turn (rad) and shift that best carry each point onto the
    line through its target (point-to-line ICP, linearised)."""
    across = np.einsum("ni,ni->n", points - targets, normals)
    turn_lever = points[:, 0] * normals[:, 1] - points[:, 1] * normals[:, 0]
    turn, shift_x, shift_y = np.linalg.lstsq(
        np.column_stack([turn_lever, normals]), -across, rcond=None)[0]
    return turn, np.array([shift_x, shift_y])


def rotation_by(turn_rad):
    return np.array([[math.cos(turn_rad), -math.sin(turn_rad)],
                     [math.sin(turn_rad), math.cos(turn_rad)]])


def rigid_fit_m(before, after):
    """How far the scanner moved between two sets of points of a still room."""
    return float(np.hypot(*rigid_fit(before, after)[1]))


def rigid_fit(before, after, guess_turn_rad=0.0):
    """The turn (rad) and shift of the rigid move that best fits before's
    points onto the walls through after's (2D ICP, point to line), starting
    from guess_turn_rad."""
    after_normals = wall_normals(after)
    rotation, shift = rotation_by(guess_turn_rad), np.zeros(2)
    for _ in range(FIT_MAX_ROUNDS):
        moved = before @ rotation.T + shift
        distances, indices = nearest(moved, after)
        close = distances <= np.percentile(distances, FIT_KEEP_PERCENT)
        turn_rad, step_shift = line_fit_step(moved[close],
                                             after[indices[close]],
                                             after_normals[indices[close]])
        step_rotation = rotation_by(turn_rad)
        rotation = step_rotation @ rotation
        shift = step_rotation @ shift + step_shift
        step_m = np.abs(moved @ step_rotation.T + step_shift - moved).max()
        if step_m < FIT_SETTLED_M:
            break
    return math.atan2(rotation[1, 0], rotation[0, 0]), shift


def moved_m(track, start_s, end_s):
    """How far a track of (stamp, x, y, yaw) rows moved from its first pose
    at or after start_s to its first at or after end_s."""
    first, last = np.searchsorted(track[:, 0], [start_s, end_s]).clip(
        0, len(track) - 1)
    return float(np.hypot(*(track[last, 1:3] - track[first, 1:3])))


def load(bag_path):
    """read_bag's, after checking each is there."""
    arrived_s, left_s, scans, odom = read_bag(bag_path)
    if not arrived_s or not scans or not len(odom):
        sys.exit(f"No follower arrivals, /scan or odom -> base_link in "
                 f"{bag_path}")
    return arrived_s, left_s, scans, odom


def read_bag(bag_path):
    """The follower's arrival and departure times, each scan as (stamp,
    points), and odom -> base_link as (stamp, x, y, yaw) rows."""
    arrived_s, left_s, scans, odom = [], [], [], []
    for topic, msg in bag_messages(bag_path, ["/rosout", "/scan", "/tf"]):
        if topic == "/scan":
            scans.append((header_stamp_s(msg), scan_points(msg)))
        elif topic == "/tf":
            for transform in msg.transforms:
                if (transform.header.frame_id, transform.child_frame_id) == \
                        ("odom", "base_link"):
                    shift, rotation = (transform.transform.translation,
                                       transform.transform.rotation)
                    odom.append((header_stamp_s(transform), shift.x, shift.y,
                                 yaw_from_quaternion(rotation.z, rotation.w)))
        elif msg.name == "follower":
            log_s = msg.stamp.sec + msg.stamp.nanosec * 1e-9
            if msg.msg.startswith("At the goal"):
                arrived_s.append(log_s)
            elif msg.msg.startswith("Following a path"):
                left_s.append(log_s)
    odom = np.array(odom).reshape(-1, 4)
    return arrived_s, left_s, scans, odom[np.argsort(odom[:, 0], kind="stable")]


def points_between(scans, start_s, end_s):
    return np.vstack([points for stamp_s, points in scans
                      if start_s <= stamp_s < end_s])


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    arrived_s, left_s, scans, odom = load(sys.argv[1])
    tracks = {"recorded": odom}
    for path in sys.argv[2:]:
        tracks[os.path.basename(path)] = replay_poses(path)
    spans = standing_spans(arrived_s, left_s, scans[-1][0])
    largest_cm = {"scans": 0.0, **{name: 0.0 for name in tracks}}
    print(f"{len(spans)} stands; how far each says the robot moved:")
    for goal, (start_s, end_s) in enumerate(spans, 1):
        moves_cm = {"scans": 100 * rigid_fit_m(
            points_between(scans, start_s, start_s + SCANS_S),
            points_between(scans, end_s - SCANS_S, end_s))}
        for name, track in tracks.items():
            moves_cm[name] = 100 * moved_m(track, start_s, end_s)
        for name, move_cm in moves_cm.items():
            largest_cm[name] = max(largest_cm[name], move_cm)
        print(f"  goal {goal} ({end_s - start_s:4.1f} s): " + ", ".join(
            f"{name} {move_cm:.2f} cm" for name, move_cm in moves_cm.items()))
    print("Largest: " + ", ".join(f"{name} {move_cm:.2f} cm"
                                  for name, move_cm in largest_cm.items()))


if __name__ == "__main__":
    main()

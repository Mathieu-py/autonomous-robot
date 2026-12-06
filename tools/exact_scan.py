#!/usr/bin/env python3
"""The simulator's LiDAR, exact: republishes the loopback simulator's scan,
remapped to sim_scan, on /scan, each range recast from the simulator's map to
1 mm. The simulator's own steps cell to cell and can slip past a corner cell,
reading up to a cell (5 cm) long, so near corners the robot came that much
nearer than it saw. sim.launch.py runs it.
Run: exact_scan.py <map without .yaml> [NOISE_M]
with NOISE_M the standard deviation of a normal error on each range (0)."""
import os
import signal
import sys

import numpy as np

from add_box import OCCUPIED, read_pgm, read_yaml_fields
from odom_drive import yaw_from_quaternion

STEP_M = 0.002  # along each beam: ranges within 1 mm
# Past any wall of a room; further beams count as no echo, and cost less.
MAX_RANGE_M = 6.0


def load_map(map_base):
    """The occupied cells, bottom row first, the map's origin and its cell size."""
    fields = read_yaml_fields(open(map_base + ".yaml").read())
    image = os.path.join(os.path.dirname(map_base), fields["image"])
    width, height, _, pixels = read_pgm(open(image, "rb").read())
    origin = tuple(float(v) for v in fields["origin"].strip("[]").split(",")[:2])
    occupied = np.frombuffer(bytes(pixels), dtype=np.uint8).reshape(height, width)[::-1]
    return occupied == OCCUPIED, origin, float(fields["resolution"])


def exact_ranges(occupied, origin, resolution_m, laser_x, laser_y, angles_rad, max_m):
    """Each beam's range to the first occupied cell it enters, inf if none
    within max_m."""
    steps_m = np.arange(1, int(max_m / STEP_M) + 1) * STEP_M
    xs = laser_x + np.outer(np.cos(angles_rad), steps_m)
    ys = laser_y + np.outer(np.sin(angles_rad), steps_m)
    cols = np.floor((xs - origin[0]) / resolution_m).astype(int)
    rows = np.floor((ys - origin[1]) / resolution_m).astype(int)
    on_map = (cols >= 0) & (cols < occupied.shape[1]) & (rows >= 0) & (rows < occupied.shape[0])
    hits = np.zeros(xs.shape, dtype=bool)
    hits[on_map] = occupied[rows[on_map], cols[on_map]]
    return np.where(hits.any(axis=1), (hits.argmax(axis=1) + 0.5) * STEP_M, np.inf)


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from rclpy.utilities import remove_ros_args
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    args = remove_ros_args(sys.argv)  # a launch file adds its own
    if len(args) not in (2, 3):
        sys.exit(__doc__)
    occupied, origin, resolution_m = load_map(os.path.expanduser(args[1]))
    noise_m = float(args[2]) if len(args) == 3 else 0.0
    noise = np.random.default_rng()

    # Ctrl+C as KeyboardInterrupt, not a shutdown mid-publish, even started
    # in the background, which ignores it.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = rclpy.create_node("exact_scan")
    tf = Buffer()
    TransformListener(tf, node)
    publisher = node.create_publisher(LaserScan, "scan", qos_profile_sensor_data)

    def republish(scan):
        try:
            laser = tf.lookup_transform("map", scan.header.frame_id, Time()).transform
        except TransformException:
            return  # not on the map yet
        yaw_rad = yaw_from_quaternion(laser.rotation.z, laser.rotation.w)
        angles_rad = yaw_rad + scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
        ranges = exact_ranges(occupied, origin, resolution_m, laser.translation.x,
                              laser.translation.y, angles_rad,
                              min(scan.range_max, MAX_RANGE_M))
        if noise_m > 0.0:
            ranges = ranges + noise.normal(0.0, noise_m, len(ranges))
        scan.ranges = ranges.tolist()
        publisher.publish(scan)

    node.create_subscription(LaserScan, "sim_scan", republish, qos_profile_sensor_data)
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)  # back in Python, for Ctrl+C
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

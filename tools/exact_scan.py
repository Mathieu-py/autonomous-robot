#!/usr/bin/env python3
"""The simulator's LiDAR, exact and shaped as the C1's: on each of the loopback
simulator's scans, remapped to sim_scan, publishes one on /scan with the C1's
720 beams, each range cast cell by cell to where it enters the simulator's map,
to 12 m. The simulator's own steps cell to cell and can slip past a corner
cell, reading up to a cell (5 cm) long, and has 240 beams, which SLAM Toolbox
won't take as the C1's. RViz's Publish Point (/clicked_point) draws a 0.3 m box
there, for something put in the robot's way. sim.launch.py runs it.
Run: exact_scan.py <map without .yaml> [NOISE_M [FRAME]]
with NOISE_M the standard deviation of a normal error on each range (0), and
FRAME the frame the map lies in as the simulator moves the robot: map (the
default), or odom when SLAM publishes map -> odom, the simulator's start being
the map's origin."""
import os
import signal
import sys

import numpy as np

from add_box import OCCUPIED, box_cells, read_pgm, read_yaml_fields
from odom_drive import yaw_from_quaternion

# The C1's scan, as sllidar_ros2 publishes it: 720 beams from -pi to pi.
BEAMS = 720
ANGLE_MIN_RAD = -np.pi
ANGLE_INCREMENT_RAD = 2 * np.pi / (BEAMS - 1)
RANGE_MIN_M = 0.05
RANGE_MAX_M = 16.0
CAST_M = 12.0  # the C1's reach; further beams count as no echo
BOX_M = 0.3


def load_map(map_base):
    """The occupied cells, bottom row first, the map's origin and its cell size."""
    fields = read_yaml_fields(open(map_base + ".yaml").read())
    image = os.path.join(os.path.dirname(map_base), fields["image"])
    width, height, _, pixels = read_pgm(open(image, "rb").read())
    origin = tuple(float(v) for v in fields["origin"].strip("[]").split(",")[:2])
    occupied = np.frombuffer(bytes(pixels), dtype=np.uint8).reshape(height, width)[::-1]
    return occupied == OCCUPIED, origin, float(fields["resolution"])


def exact_ranges(occupied, origin, resolution_m, laser_x, laser_y, angles_rad, max_m):
    """Each beam's range to where it enters the first occupied cell, inf if none
    within max_m: cell by cell along it (Amanatides and Woo), all beams at once."""
    height, width = occupied.shape
    u = (laser_x - origin[0]) / resolution_m  # in cells
    v = (laser_y - origin[1]) / resolution_m
    dx, dy = np.cos(angles_rad), np.sin(angles_rad)
    with np.errstate(divide="ignore", invalid="ignore"):
        # How far along the beam, in cells, one cell's width or height takes it.
        across_col = np.abs(1.0 / dx)
        across_row = np.abs(1.0 / dy)
        # And to its first cell's next border.
        next_col = np.nan_to_num(np.where(dx > 0, np.floor(u) + 1 - u, u - np.floor(u)) * across_col,
                                 nan=np.inf, posinf=np.inf)
        next_row = np.nan_to_num(np.where(dy > 0, np.floor(v) + 1 - v, v - np.floor(v)) * across_row,
                                 nan=np.inf, posinf=np.inf)
    step_col = np.where(dx > 0, 1, -1)
    step_row = np.where(dy > 0, 1, -1)
    beam = np.arange(len(angles_rad))
    col = np.full(len(beam), int(np.floor(u)))
    row = np.full(len(beam), int(np.floor(v)))
    entered = np.zeros(len(beam))  # how far along the beam it entered its cell
    ranges = np.full(len(beam), np.inf)
    max_cells = max_m / resolution_m
    while len(beam):
        on_map = (col >= 0) & (col < width) & (row >= 0) & (row < height)
        hit = np.zeros(len(beam), dtype=bool)
        hit[on_map] = occupied[row[on_map], col[on_map]]
        ranges[beam[hit]] = entered[hit] * resolution_m
        is_col_next = next_col < next_row
        entered = np.where(is_col_next, next_col, next_row)
        col = np.where(is_col_next, col + step_col, col)
        row = np.where(is_col_next, row, row + step_row)
        next_col = np.where(is_col_next, next_col + across_col, next_col)
        next_row = np.where(is_col_next, next_row, next_row + across_row)
        # A beam that has left the map never comes back onto it.
        going = ~hit & on_map & (entered <= max_cells)
        beam, col, row, entered = beam[going], col[going], row[going], entered[going]
        next_col, next_row = next_col[going], next_row[going]
        step_col, step_row = step_col[going], step_row[going]
        across_col, across_row = across_col[going], across_row[going]
    return ranges


def draw_box(occupied, origin, resolution_m, x, y):
    """Marks a BOX_M box centred on (x, y) occupied; its cell count."""
    height, width = occupied.shape
    cols, rows_from_top = box_cells(width, height, resolution_m, origin, x, y, BOX_M)
    for row in rows_from_top:
        occupied[height - 1 - row, cols.start:cols.stop] = True
    return len(cols) * len(rows_from_top)


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from rclpy.utilities import remove_ros_args
    from geometry_msgs.msg import PointStamped
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    args = remove_ros_args(sys.argv)  # a launch file adds its own
    if len(args) not in (2, 3, 4):
        sys.exit(__doc__)
    occupied, origin, resolution_m = load_map(os.path.expanduser(args[1]))
    occupied = occupied.copy()  # boxes get drawn in
    noise_m = float(args[2]) if len(args) >= 3 else 0.0
    frame = args[3] if len(args) == 4 else "map"
    noise = np.random.default_rng()

    # Ctrl+C as KeyboardInterrupt, not a shutdown mid-publish, even started
    # in the background, which ignores it.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = rclpy.create_node("exact_scan")
    tf = Buffer()
    TransformListener(tf, node)
    publisher = node.create_publisher(LaserScan, "scan", qos_profile_sensor_data)
    beam_angles_rad = ANGLE_MIN_RAD + np.arange(BEAMS) * ANGLE_INCREMENT_RAD

    def publish_from(sim_scan):
        try:
            laser = tf.lookup_transform(frame, sim_scan.header.frame_id, Time()).transform
        except TransformException:
            return  # not on the map yet
        yaw_rad = yaw_from_quaternion(laser.rotation.z, laser.rotation.w)
        ranges = exact_ranges(occupied, origin, resolution_m, laser.translation.x,
                              laser.translation.y, yaw_rad + beam_angles_rad, CAST_M)
        if noise_m > 0.0:
            ranges = ranges + noise.normal(0.0, noise_m, BEAMS)
        scan = LaserScan()
        scan.header = sim_scan.header
        scan.angle_min = ANGLE_MIN_RAD
        scan.angle_max = ANGLE_MIN_RAD + (BEAMS - 1) * ANGLE_INCREMENT_RAD
        scan.angle_increment = ANGLE_INCREMENT_RAD
        scan.scan_time = 0.1
        scan.time_increment = 0.1 / BEAMS
        scan.range_min = RANGE_MIN_M
        scan.range_max = RANGE_MAX_M
        scan.ranges = ranges.tolist()
        publisher.publish(scan)

    def add_box_at(point):
        cells = draw_box(occupied, origin, resolution_m, point.point.x, point.point.y)
        node.get_logger().info(
            f"A {BOX_M:.1f} m box at ({point.point.x:.2f}, {point.point.y:.2f}), {cells} cells")

    node.create_subscription(LaserScan, "sim_scan", publish_from, qos_profile_sensor_data)
    node.create_subscription(PointStamped, "clicked_point", add_box_at, 10)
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

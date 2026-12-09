#!/usr/bin/env python3
"""The LiDAR's scans on /scan, stamped when they were taken. sllidar_ros2
stamps a scan as it starts waiting for the sweep, so its scans matched the
EKF's heading offset_s later (tools/scan_lag.py: 75-85 ms, 32 turns, 7-8
December 2026), and SLAM Toolbox takes a whole scan as seen at its stamp.
robot.launch.py runs it on the driver's output, remapped to scan_raw.
Run: scan_restamp.py --ros-args -p offset_s:=0.08"""
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

QUEUE = 10  # as the driver's own publisher


def main():
    rclpy.init()
    node = rclpy.create_node("scan_restamp")
    offset = Duration(seconds=node.declare_parameter("offset_s", 0.08).value)
    publisher = node.create_publisher(LaserScan, "scan", QUEUE)

    def restamp(scan):
        scan.header.stamp = (Time.from_msg(scan.header.stamp) + offset).to_msg()
        publisher.publish(scan)

    node.create_subscription(LaserScan, "scan_raw", restamp, QUEUE)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

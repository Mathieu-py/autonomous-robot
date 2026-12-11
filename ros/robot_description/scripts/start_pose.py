#!/usr/bin/env python3
"""The simulator's start pose: sends the loopback simulator the start mark on
/initialpose each second until its LiDAR, remapped to sim_scan, scans, which
it does once it has a pose; then exits. A pose sent while the two are still
finding each other can be lost. sim.launch.py runs it."""
import signal


def main():
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import LaserScan

    # Ctrl+C as KeyboardInterrupt, as simulated_lidar.py's.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = rclpy.create_node("start_pose")
    publisher = node.create_publisher(PoseWithCovarianceStamped, "initialpose", 10)
    on_the_start_mark = PoseWithCovarianceStamped()
    on_the_start_mark.header.frame_id = "map"
    on_the_start_mark.pose.pose.orientation.w = 1.0
    scanned = []
    node.create_subscription(LaserScan, "sim_scan", lambda _: scanned.append(True),
                             qos_profile_sensor_data)
    node.create_timer(1.0, lambda: publisher.publish(on_the_start_mark))
    try:
        while not scanned:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

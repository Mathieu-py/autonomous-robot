"""Drive to a list of goals on the map, one after another, and measure each run
by the robot's map pose (map -> base_link): time, path length, success.

Sends each goal on /goal_pose, which RViz's "2D Goal Pose" uses, so it measures
Nav2 and our own planner and follower alike; it waits for a stack to listen
there, as a goal sent sooner is lost. A goal counts as reached once the
robot stands still within ARRIVED_M of it; one that takes longer than
TIMEOUT_S fails and is stopped. Ctrl+C stops it too, with a goal where the
robot stands.

Usage (ROS 2 sourced; localization and a navigation stack running), on the Pi:
  python3 tools/goal_runs.py <goals.csv> <results.csv>
The goals CSV has goal, x_m, y_m, yaw_deg in the map frame.
"""
import csv
import math
import signal
import sys
import time

from odom_drive import yaw_from_quaternion

ARRIVED_M = 0.10  # past Nav2's 0.05 m goal tolerance
STILL_M = 0.005  # moved less than this, and turned less than STILL_RAD, ...
STILL_RAD = math.radians(1.0)
STILL_S = 1.0  # ... over this long: stopped
TIMEOUT_S = 90.0
PAUSE_S = 2.0  # between goals
POSE_PERIOD_S = 0.05
MAP_FRAME = "map"
BASE_FRAME = "base_link"
# Their /goal_pose subscriptions: our planner's, Nav2's.
GOAL_LISTENERS = {"planner", "bt_navigator"}


class RunTracker:
    """One run's path and whether the robot has come to rest at the goal."""

    def __init__(self, goal_x, goal_y):
        self.goal = (goal_x, goal_y)
        self.poses = []  # (t_s, x, y, yaw)
        self.path_m = 0.0

    def feed(self, t_s, x, y, yaw):
        if self.poses:
            self.path_m += math.hypot(x - self.poses[-1][1],
                                      y - self.poses[-1][2])
        self.poses.append((t_s, x, y, yaw))

    def distance_to_goal(self):
        _, x, y, _ = self.poses[-1]
        return math.hypot(x - self.goal[0], y - self.goal[1])

    def is_still(self):
        """Neither moved nor turned over the last STILL_S: a robot turning on
        the spot to the goal's heading isn't done."""
        t_now = self.poses[-1][0]
        if t_now - self.poses[0][0] < STILL_S:
            return False
        recent = [p for p in self.poses if p[0] >= t_now - STILL_S]
        _, x, y, yaw = self.poses[-1]
        return all(math.hypot(x - px, y - py) < STILL_M and
                   abs(math.remainder(yaw - pyaw, 2 * math.pi)) < STILL_RAD
                   for _, px, py, pyaw in recent)

    def has_arrived(self):
        return self.distance_to_goal() < ARRIVED_M and self.is_still()


def read_goals(path):
    with open(path, newline="") as f:
        return [(row["goal"], float(row["x_m"]), float(row["y_m"]),
                 math.radians(float(row["yaw_deg"])))
                for row in csv.DictReader(f)]


def is_stack_listening(subscriber_nodes, matched_count):
    """A navigation stack subscribes to /goal_pose, and the publisher has
    matched every subscriber seen, a recorder say: a goal sent sooner is
    lost."""
    return (bool(GOAL_LISTENERS & set(subscriber_nodes))
            and matched_count >= len(subscriber_nodes))


def yaw_error_deg(yaw, goal_yaw):
    return math.degrees(abs(math.remainder(yaw - goal_yaw, 2 * math.pi)))


def result_row(name, goal_yaw, tracker, arrival_s):
    """One run's CSV row, from its first pose to its last."""
    _, start_x, start_y, _ = tracker.poses[0]
    _, _, _, end_yaw = tracker.poses[-1]
    goal_x, goal_y = tracker.goal
    return {"goal": name, "success": arrival_s is not None,
            "time_s": "" if arrival_s is None else round(arrival_s, 2),
            "path_m": round(tracker.path_m, 3),
            "straight_m": round(math.hypot(goal_x - start_x,
                                           goal_y - start_y), 3),
            "end_error_m": round(tracker.distance_to_goal(), 3),
            "end_yaw_error_deg": round(yaw_error_deg(end_yaw, goal_yaw), 1)}


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    goals = read_goals(sys.argv[1])

    # Imported here so the tests run without ROS sourced.
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from tf2_ros import TransformException
    from tf2_ros.buffer import Buffer
    from tf2_ros.transform_listener import TransformListener

    # Ctrl+C, a closed terminal and kill all reach the stop below.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for stop_signal in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(stop_signal, signal.default_int_handler)
    node = rclpy.create_node("goal_runs")
    goal_publisher = node.create_publisher(PoseStamped, "goal_pose", 10)
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)  # noqa: F841, kept alive

    def read_pose():
        try:
            t = tf_buffer.lookup_transform(MAP_FRAME, BASE_FRAME, Time())
        except TransformException:
            return None
        r = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                yaw_from_quaternion(r.z, r.w))

    def spin_for(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=max(end - time.monotonic(), 0.0))

    def send_goal(x, y, yaw):
        goal = PoseStamped()
        goal.header.frame_id = MAP_FRAME
        goal.header.stamp = node.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y = x, y
        goal.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.orientation.w = math.cos(yaw / 2)
        goal_publisher.publish(goal)

    def stack_is_listening():
        subscribers = node.get_subscriptions_info_by_topic(
            goal_publisher.topic_name)
        return is_stack_listening([s.node_name for s in subscribers],
                                  goal_publisher.get_subscription_count())

    def wait_for_stack():
        if not stack_is_listening():
            print("Waiting for a navigation stack on /goal_pose (is it "
                  "running?)")
        while not stack_is_listening():
            spin_for(0.1)

    def wait_for_pose():
        pose = read_pose()
        while pose is None:
            print(f"Waiting for {MAP_FRAME} -> {BASE_FRAME} (is localization "
                  "running?)")
            spin_for(1.0)
            pose = read_pose()
        return pose

    def stop_where_it_stands():
        """A goal where the robot stands stops both stacks."""
        pose = read_pose()
        if pose is None:
            print("No map pose: no stop goal sent.")
            return
        send_goal(*pose)
        spin_for(0.5)  # to send it before exiting

    def run_to(x, y, yaw):
        """Drives to one goal from where the robot stands; returns its tracker
        and arrival time, or None once stopped after TIMEOUT_S."""
        tracker = RunTracker(x, y)
        wait_for_stack()
        start_pose = wait_for_pose()
        start_s = time.monotonic()
        tracker.feed(start_s, *start_pose)
        send_goal(x, y, yaw)
        while time.monotonic() - start_s < TIMEOUT_S:
            spin_for(POSE_PERIOD_S)
            pose = read_pose()
            if pose is None:
                continue
            tracker.feed(time.monotonic(), *pose)
            if tracker.has_arrived():
                return tracker, time.monotonic() - STILL_S - start_s
        print(f"Not reached in {TIMEOUT_S:.0f} s: stopping.")
        stop_where_it_stands()
        return tracker, None

    rows = []
    try:
        for name, x, y, yaw in goals:
            spin_for(PAUSE_S)
            tracker, arrival_s = run_to(x, y, yaw)
            row = result_row(name, yaw, tracker, arrival_s)
            rows.append(row)
            print(row)
    except KeyboardInterrupt:
        print("Interrupted: stopping.")
        stop_where_it_stands()
    finally:
        if rows:
            with open(sys.argv[2], "w", newline="") as f:
                writer = csv.DictWriter(f, fieldnames=list(rows[0]))
                writer.writeheader()
                writer.writerows(rows)
            reached = [r for r in rows if r["success"]]
            print(f"{len(reached)} of {len(rows)} goals reached; results in "
                  f"{sys.argv[2]}")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

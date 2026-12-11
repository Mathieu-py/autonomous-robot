"""Explores worlds in the simulator with our stack, start to finish, and scores
each run: time, path, speed, how much of the way was retraced, the floor
mapped, how near the walls its centre came and how far off it ended. The worlds run at once,
each on a ROS_DOMAIN_ID of its own, so they can't see each other or the robot.
Laptop only; needs sim.launch.py's packages and the workspace built.
Run, with ROS 2 and the workspace sourced:
  python3 tools/sim_explore.py ~/maps/room-solid ~/maps/room2-hollow
Worlds are maps, named without the extension, closed all round: solid_world.py's
or hollow_world.py's. Each run's logs and bag go in ~/sim/<date and time>/<world>.
Give a world twice to run it twice. It prints a row a run, and fails if any
run didn't get back to the start."""
import concurrent.futures
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time

import numpy as np

from bag_reader import bag_messages, header_stamp_s
from hollow_world import grown, joined_to
from odom_drive import yaw_from_quaternion
from simulated_lidar import load_map
from standing_drift import nearest

FIRST_DOMAIN_ID = 60
LAUNCH_APART_S = 8.0  # all at once, SLAM Toolbox can miss its start
TRIES = 3  # the simulator sometimes starts with SLAM Toolbox getting no scans
START_S = 60.0
LIMIT_S = 1100.0  # the planner's 900 s, and time to get back
NOISE_M = 0.01  # the C1's, on each range
ROBOT_RADIUS_M = 0.127
TOPICS = ["/tf", "/tf_static", "/map", "/scan", "/plan", "/frontiers", "/goal_dropped",
          "/bumper_hits", "/cmd_vel", "/rosout"]

TRACK_STEP_S = 0.5
RETRACED_M = 0.25
RETRACED_AFTER_S = 20.0

HEADINGS = ("world", "explored", "back", "path", "top speed", "goals", "dropped", "retraced",
            "floor", "nearest wall", "ended")


is_stopping = threading.Event()  # on Ctrl+C


# What a run's numbers come from, without ROS.

def log_times_s(log_text):
    """When it began exploring, had no frontier left, and got back, by the
    planner's log; None for what hasn't happened."""
    def first(*phrases):
        for line in log_text.splitlines():
            stamp = re.search(r"\[(\d+\.\d+)\] \[planner\]: (.*)", line)
            if stamp and stamp.group(2).startswith(phrases):
                return float(stamp.group(1))
        return None
    return (first("Exploring"), first("No frontier left", "Out of time"),
            first("Explored, and back"))


def path_length_m(track):
    """Along (time, x, y, yaw) rows."""
    return float(np.hypot(*np.diff(track[:, 1:3], axis=0).T).sum())


def retraced_share(track):
    """The share of the track within RETRACED_M of where the robot was over
    RETRACED_AFTER_S before."""
    retraced = 0
    for t, x, y, _ in track:
        before = track[track[:, 0] < t - RETRACED_AFTER_S]
        if len(before) and np.hypot(before[:, 1] - x, before[:, 2] - y).min() < RETRACED_M:
            retraced += 1
    return retraced / len(track)


def reachable_floor(occupied, resolution_m, start_row, start_col):
    """The floor the robot's circle can cover from its start."""
    radius_cells = int(round(ROBOT_RADIUS_M / resolution_m))
    middle = joined_to(~grown(occupied, radius_cells), start_row, start_col)
    return grown(middle, radius_cells) & ~occupied


# Running.

def run(world, out_dir, domain_id):
    """One run, tried again if the simulator doesn't start; its log's path."""
    env = os.environ | {"ROS_DOMAIN_ID": str(domain_id),
                        "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
                        "ROS_LOG_DIR": os.path.join(out_dir, "ros")}
    for attempt in range(TRIES):
        if is_stopping.is_set():
            break
        attempt_dir = os.path.join(out_dir, f"try{attempt + 1}")
        os.makedirs(attempt_dir)
        started = []

        def start(name, *command):
            log = open(os.path.join(attempt_dir, name + ".log"), "w")
            started.append(subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                            env=env, start_new_session=True))
            return log.name

        try:
            start("sim", "ros2", "launch", "robot_description", "sim.launch.py", "explore:=true",
                  f"sim_map:={world}", f"noise_m:={NOISE_M}")
            is_stopping.wait(10.0)
            start("bag", "ros2", "bag", "record", "-o", os.path.join(attempt_dir, "bag"), *TOPICS)
            is_stopping.wait(3.0)
            log = start("nav", "ros2", "launch", "robot_description", "robot_nav.launch.py",
                        "explore:=true")
            if wait_for(log, "Exploring", START_S):
                wait_for(log, "Explored", LIMIT_S)
                return attempt_dir
        finally:
            stop(started)
    return None


def wait_for(log, text, limit_s):
    end_s = time.monotonic() + limit_s
    while time.monotonic() < end_s and not is_stopping.is_set():
        with open(log) as f:
            if any(f"[planner]: {text}" in line for line in f):
                return True
        is_stopping.wait(0.5)
    return False


def stop(processes):
    """Newest first, so the bag closes while the simulator's still there."""
    for process in reversed(processes):
        signal_group(process, signal.SIGTERM if "bag" in process.args else signal.SIGINT)
        try:
            process.wait(10.0)
        except subprocess.TimeoutExpired:
            pass
        signal_group(process, signal.SIGKILL)


def signal_group(process, sign):
    try:
        os.killpg(process.pid, sign)
    except ProcessLookupError:
        pass


# Scoring.

def explore(world, out_dir, domain_id):
    """Runs a world and scores it: its row, whatever goes wrong."""
    failed = (os.path.basename(world), "DIDN'T START") + ("",) * (len(HEADINGS) - 2)
    run_dir = run(world, out_dir, domain_id)
    if not run_dir or is_stopping.is_set():
        return failed
    try:
        return score(world, run_dir)
    except Exception as error:  # so one run's bag doesn't lose the others' rows
        print(f"{run_dir}: {error!r}", file=sys.stderr)
        return (failed[0], "NOT SCORED") + failed[2:]


def score(world, run_dir):
    """The run's row: HEADINGS."""
    with open(os.path.join(run_dir, "nav.log")) as f:
        log = f.read()
    start_s, done_s, back_s = log_times_s(log)
    track, last_map, top_mps, dropped = read_bag(os.path.join(run_dir, "bag"), start_s, back_s)
    end_s = back_s or track[-1][0]
    _, x, y, yaw = track[-1]
    occupied, origin, resolution_m = load_map(world)
    walls = origin + (np.argwhere(occupied)[:, ::-1] + 0.5) * resolution_m
    nearest_m = nearest(track[:, 1:3], walls)[0].min()
    return (os.path.basename(world),
            f"{(done_s or end_s) - start_s:.0f} s",
            f"{end_s - start_s:.0f} s" if back_s else "NOT BACK",
            f"{path_length_m(track):.1f} m",
            f"{top_mps:.2f} m/s",
            str(len(re.findall(r"\[planner\]: Planned", log))),
            str(dropped),
            f"{100 * retraced_share(track[track[:, 0] <= (done_s or end_s)]):.0f}%",
            f"{100 * floor_known(occupied, origin, resolution_m, last_map):.1f}%",
            f"{100 * nearest_m:.0f} cm",
            f"{100 * math.hypot(x, y):.1f} cm, "
            f"{abs(math.degrees(math.remainder(yaw, 2 * math.pi))):.1f}°")


def read_bag(bag, start_s, back_s):
    """The robot's track from start to back, as (time, x, y, yaw) rows in the
    simulator's frame, where its start is the origin; SLAM Toolbox's last map;
    the fastest command; and how many goals were dropped."""
    track, last, last_map, top_mps, dropped = [], None, None, 0.0, 0
    for topic, msg in bag_messages(bag, ["/tf", "/map", "/cmd_vel", "/goal_dropped"]):
        if topic == "/map":
            last_map = msg
        elif topic == "/cmd_vel":
            top_mps = max(top_mps, msg.linear.x)
        elif topic == "/goal_dropped":
            dropped += 1
        else:
            for t in msg.transforms:
                stamp_s = header_stamp_s(t)
                if (t.child_frame_id == "base_link" and stamp_s >= start_s
                        and stamp_s <= (back_s or math.inf)):
                    p, q = t.transform.translation, t.transform.rotation
                    last = (stamp_s, p.x, p.y, yaw_from_quaternion(q.z, q.w))
                    if not track or stamp_s >= track[-1][0] + TRACK_STEP_S:
                        track.append(last)
    return np.array(track + [last]), last_map, top_mps, dropped  # ends where the robot did


def floor_known(occupied, origin, resolution_m, explored):
    """The share of the world's floor the robot can cover that its map knows."""
    start_row, start_col = int(-origin[1] / resolution_m), int(-origin[0] / resolution_m)
    cells = np.argwhere(reachable_floor(occupied, resolution_m, start_row, start_col))
    points = origin + (cells[:, ::-1] + 0.5) * resolution_m
    info = explored.info
    data = np.array(explored.data, dtype=np.int8).reshape(info.height, info.width)
    cols, rows = np.floor((points - (info.origin.position.x, info.origin.position.y))
                          / info.resolution).astype(int).T
    on_map = (cols >= 0) & (cols < info.width) & (rows >= 0) & (rows < info.height)
    return float((data[rows[on_map], cols[on_map]] >= 0).sum() / len(points))


def print_table(rows):
    widths = [max(len(row[i]) for row in rows) for i in range(len(HEADINGS))]
    for row in rows:
        print("  ".join(value.ljust(width) for value, width in zip(row, widths)).rstrip())


def main():
    if len(sys.argv) < 2 or sys.argv[1].startswith("-"):
        sys.exit(__doc__)
    worlds = [os.path.abspath(os.path.expanduser(world)) for world in sys.argv[1:]]
    for world in worlds:
        if not os.path.exists(world + ".yaml"):
            sys.exit(f"No map {world}.yaml")
    out = os.path.expanduser(time.strftime("~/sim/%Y-%m-%d-%H%M%S"))
    print(f"Logs and bags in {out}")
    with concurrent.futures.ThreadPoolExecutor(len(worlds)) as pool:
        runs = []
        try:
            for i, world in enumerate(worlds):
                world_dir = os.path.join(out, f"{i + 1}-{os.path.basename(world)}")
                runs.append(pool.submit(explore, world, world_dir, FIRST_DOMAIN_ID + i))
                time.sleep(LAUNCH_APART_S)
            rows = [r.result() for r in runs]
        except KeyboardInterrupt:
            print("Stopping the simulators")
            is_stopping.set()
            sys.exit(1)  # once the pool's runs have stopped theirs
    print_table([HEADINGS] + rows)
    if any(row[2] in ("", "NOT BACK") for row in rows):
        sys.exit(1)


if __name__ == "__main__":
    main()

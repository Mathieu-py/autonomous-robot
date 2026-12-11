# Milestone 4: Go places

Finished on 30 November 2026. Click a goal in RViz and the robot drives there, with our own A* planner and pure-pursuit follower. On five goals across a room, driven back to back with Nav2 in the same cleared room, ours took 122.9 s over 18.42 m and Nav2 122.0 s over 18.46 m: within 1% on both, and both reached all five. Ours stopped within 4.8° of each goal's heading, Nav2 within 14.1°; Nav2 stopped nearer the goals themselves, within 4.4 cm against our 6.7 cm.

This describes the robot on that date. [Milestone 5](milestone-5.md) since replaced its stops with obstacle avoidance and a safety stop, added the bumper, and plans round its larger radius.

**Done when** ([build plan](build-plan.md)): click a goal in RViz and it drives there; path length and time compared with Nav2.

| Check | Measured | Data |
| --- | --- | --- |
| Click a goal in RViz and it drives there | Our planner and follower drive to RViz's 2D Goal Pose, stop for a person stepping in front, and carry on once they step aside | [Pi setup, section 14](pi-setup.md#14-driving-to-goals-with-our-own-planner-and-follower) |
| Path length and time against Nav2 | Five room goals, back to back in the same cleared room: ours 122.9 s and 18.42 m against 16.5 m of straight lines, Nav2 122.0 s and 18.46 m against 16.6 m; 5 of 5 each | [Runs 02 and 03](../results/README.md#navigation-nav) |
| Where each stops | Ours 4.3–6.7 cm and 1.8–4.8° from the goals; Nav2 3.7–4.4 cm and 2.1–14.1° | Runs 02 and 03 |
| Where it is on the map | Back on the start mark after a loop, the map pose read 3 mm and 0.4° from where it started | [Pi setup, section 12](pi-setup.md#12-localizing-on-a-saved-map) |

![Runs 02 and 03: time, path driven and heading error at each of the five room goals, ours against Nav2](../results/nav/2026-11-30-run02-run03-ours-vs-nav2.png)

| Goal | Ours: time, path | Nav2: time, path | Straight line | Ours stopped from it | Nav2 stopped from it |
| --- | --- | --- | --- | --- | --- |
| 1 | 20.7 s, 3.46 m | 20.7 s, 3.51 m | 3.3 m | 4.4 cm, 3.0° | 3.7 cm, 2.2° |
| 2 | 32.7 s, 5.55 m | 31.5 s, 5.65 m | 4.8 m | 4.6 cm, 2.6° | 4.3 cm, 3.7° |
| 3 | 31.2 s, 4.03 m | 29.6 s, 4.05 m | 3.3 m | 6.7 cm, 4.8° | 3.7 cm, 2.1° |
| 4 | 22.6 s, 3.64 m | 23.6 s, 3.53 m | 3.4 m | 4.3 cm, 1.8° | 3.9 cm, 14.1° |
| 5 | 15.8 s, 1.74 m | 16.5 s, 1.73 m | 1.7 m | 4.5 cm, 3.3° | 4.4 cm, 5.6° |
| All | 122.9 s, 18.42 m | 122.0 s, 18.46 m | 16.5 m (Nav2 16.6 m) | | |

## What was built

**Localizing on a saved map** ([localization.launch.py](../ros/robot_description/launch/localization.launch.py), [config/localization.yaml](../ros/robot_description/config/localization.yaml)): SLAM Toolbox's localization mode, on a pose graph saved at the end of mapping, so both stacks drive the same fixed map. Started on the taped mark where mapping began, the robot needs no pose set; started anywhere else, RViz's 2D Pose Estimate places it.

**Nav2, the yardstick** ([config/nav2.yaml](../ros/robot_description/config/nav2.yaml), [nav2.launch.py](../ros/robot_description/launch/nav2.launch.py)): only the servers it needs. NavFn's A* plans through the map's free space only; Regulated Pure Pursuit drives at 0.2 m/s; costmaps from the LiDAR around the deck's 12 cm radius; a goal tolerance of 5 cm and 14.3° (0.25 rad); and a velocity smoother that keeps inside the wheels' limits (0.46 m/s and 1.05 m/s² at the wheels).

**Goal runs** ([tools/goal_runs.py](../tools/goal_runs.py), [goals-room.csv](../results/nav/goals-room.csv)): sends each goal on `/goal_pose`, the topic RViz's 2D Goal Pose uses, so it measures either stack the same way. A goal counts as reached once the robot is within 10 cm of it, neither moving nor turning; each run logs its time, the path driven by the map pose, the straight line, and how far from the goal's position and heading the robot stopped. The room's five goals cross it and end back on the start mark.

**Our planner** ([cost_grid.hpp](../ros/robot_nav/include/robot_nav/cost_grid.hpp), [a_star.hpp](../ros/robot_nav/include/robot_nav/a_star.hpp), [planner_node.cpp](../ros/robot_nav/src/planner_node.cpp)): grows the map's walls and unmapped space by the robot's 12 cm radius, and makes cells dearer within 35 cm of them, up to 5 times at the radius, so paths keep to open space. A* then searches the 5 cm cells, stepping to any of 8 neighbours but never cutting the corner of a blocked cell, from the robot's map pose to the goal. On the room's 193 × 110 cells it plans in about 1 ms on the laptop.

**Our follower** ([path_follower.hpp](../ros/robot_nav/include/robot_nav/path_follower.hpp), [velocity_ramp.hpp](../ros/robot_nav/include/robot_nav/velocity_ramp.hpp), [follower_node.cpp](../ros/robot_nav/src/follower_node.cpp)): pure pursuit with Nav2's Regulated Pure Pursuit settings. It turns on the spot while the path is more than 45° off, then steers along the arc to the path's point 0.4 m ahead, at 0.2 m/s, slower on turns tighter than 0.5 m and over the last 0.4 m. Within 5 cm of the goal it turns on the spot toward the goal's heading, at up to 1 rad/s until it's within 14.3°, and the ramp then stops the turn, which from the full rate takes about another 14°. Speeds ramp at 0.5 m/s² and 2 rad/s².

**Its stops** (`scan_stop.hpp`, replaced in milestone 5 by avoidance and a safety stop): our stack plans once, on the saved map, and doesn't see anything new. The follower waits while the LiDAR shows something in the deck's path within the distance it needs to stop, counting the scan's age, and while the robot's map pose or the scan is over 0.5 s old. While it waits it sends zero 20 times a second, so the robot holds still. While the Pico has the motors stopped, for a stalled wheel say, it drops any path. Once it's done, at the goal or on an empty or dropped path, it ramps to a stop, sends a last zero, which also clears a latched stop on the Pico, and goes quiet so teleop can drive. Ctrl+C, or closing its terminal, sends zero before the follower exits, and the planner refuses goals within 22 cm of a wall, where the LiDAR stop could hold the robot short.

**A simulator** ([sim.launch.py](../ros/robot_description/launch/sim.launch.py)): Nav2's loopback simulator on the saved map, on the laptop. It moves as commanded and sees the map's walls, so either stack and `goal_runs.py` run on it unchanged. Both stacks reached all five goals there before they drove the robot.

![Both stacks' planned paths to the room's goals, from the loopback simulator: ours in straight runs joined at 45°, Nav2's smoother but wavier](../results/nav/2026-11-30-sim-plans-ours-vs-nav2.png)

## How the two stacks differ

- **Planned paths.** A* on the grid gives straight runs joined at 45° turns; NavFn follows the slope of a cost field and gives smooth but wavy paths. In the simulator our plans totalled 18.63 m and Nav2's 19.30 m. The robot drives smoother paths than either, as both followers aim 0.4 m ahead, and the driven lengths came out within 0.04 m of each other.
- **Heading at the goal.** Both turn on the spot at up to 1 rad/s until they're inside the 14.3° (0.25 rad) tolerance, then ramp the turn down at 2 rad/s² (our ramp, Nav2's velocity smoother), which from the full rate carries them about another 14°. So a long final turn ends near the heading, and one that starts within about 25° of it can stop anywhere inside the tolerance. That, not the rule, made the difference: in the simulator, Nav2's paths reached goals 2 and 4 only 20° and 15° off their headings and it stopped 10.2° and 12.4° off, while ours, turning at 45° on A*'s grid, reached every goal at least 28° off and stopped within 1.7°. On the robot, ours stopped 3.1° off on average and Nav2 5.5°, with 14.1° at goal 4.
- **Position at the goal.** Both count a goal reached within 5 cm and hold that while turning to its heading. Nav2 stopped 4.0 cm away on average, ours 4.9 cm; at goal 3, ours read 6.7 cm away by the time it was still, so its map pose moved at least 1.7 cm while it turned on the spot, by wheel slip or a localization correction.
- **Things that aren't on the map.** Nav2 replans every second around what the LiDAR sees. Ours stops in front of them and waits.

## What went wrong and what it taught

- **A turn on the spot looked like stopping.** In the first simulator run, `goal_runs.py` called goal 5 reached while Nav2 was still turning to its heading, 115° off, because it checked only that the robot had stopped moving. It now also waits for it to stop turning.
- **Nav2's first run on the robot wasn't a fair yardstick.** In run 01, someone stood in front of the robot during one goal, a ledge lay on the way to goal 2, and something was in the way of goal 3. Nav2 went round them, taking 156.2 s over 20.9 m; in the cleared room (run 03), 122.0 s over 18.5 m. The comparison runs went back to back in the same cleared room.
- **Our stack needed a stop of its own.** Planning once on the saved map, it would have driven into the person in run 01's way: the bumper isn't on yet, and Nav2's controller checks for collisions where ours didn't. The follower now waits while the LiDAR sees something in its path.
- **The Pi's package lists were out of date.** Installing Nav2 failed on six Kerberos packages that Ubuntu had replaced since the lists were last fetched, until `sudo apt update`.
- **A results file blocked `git pull` on the Pi.** `goal_runs.py` wrote run 01 into the repo's `results/nav/` on the Pi; once the same file came from the laptop's commit, git wouldn't overwrite the Pi's copy. Runs on the Pi now go to its home folder and are copied to the laptop.
- **A review after the runs found four gaps in our stops,** none of which the runs hit. Ctrl+C left the bridge repeating the last command for 1 s; a Pico stop, from a stalled wheel say, was never cleared while following, so later goals hung; the LiDAR stop assumed a fresh scan though it drove on scans up to 0.5 s old; and goals 12–22 cm from a wall were accepted, though the LiDAR stop could hold the robot short of them, depending on how it came in. Each is fixed, and checked in the simulator.

## Not done yet

- **Going round what isn't on the map:** milestone 5's local avoidance. Until then our stack waits for the way to clear.
- **Turning while it waits.** While the LiDAR stop holds it, the robot doesn't turn either, so a wall just inside the stop zone, as when it turns on the spot near one at the start of a goal, holds it until a fresher scan shortens the zone. It happened once in the simulator, with the laptop busy. Turning on the spot toward the path while waiting would clear it, and is safe for a round robot.
- **The bumper,** and with it a larger `robot_radius` for both stacks. At 12 cm, the deck's own radius, with walls known only to the nearest 5 cm cell, the tightest gap either planner allows could leave the deck touching a wall. The extra cost near walls keeps paths clear of that in practice: in the simulator, our plans stayed 30 cm or more from the room's walls.
- **Repeat runs.** Each stack drove the five goals once in the cleared room, so how much a run varies from the next is unknown; the 1% differences may well be inside it. In the simulator, the same goals took 119.0 s with ours and 114.9 s with Nav2.
- **The driven paths.** `goal_runs.py` keeps each run's totals, not the poses along the way, so the robot's paths can't be drawn yet.
- **Smoother planned paths.** Shortcutting A*'s grid path where a straight line stays clear would make it shorter and straighter before the follower smooths it.

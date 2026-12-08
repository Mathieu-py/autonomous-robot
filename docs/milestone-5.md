# Milestone 5: Don't hit things

Finished on 8 December 2026. Our own stack now goes round what isn't on the map, backs away from what the LiDAR can't see, and stops for a hand. On the room's goals with obstacles in the way (a 50 cm box, then a 45 cm globe and a 10 cm post, and sometimes a low object only the bumper finds), it reached 119 of 120 goals over 24 tours from 6 to 8 December. Nav2, as configured for the yardstick, reached 12 of 20 over 4 tours, held up in the gaps beside the obstacles. Driven at a wall at 0.2 m/s, our safety stop stopped the robot 6.5 cm short, and Nav2's collision monitor about 3 cm; each stopped for a hand at about the same distance. By the end, ours stopped within 0.3–1.3 cm and 0.9° of each goal, and came back to within 3.2 cm of its start mark.

**Done when** ([build plan](build-plan.md)): drives around a box dropped in its path; stops for a hand in front of the LiDAR.

| Check | Measured | Data |
| --- | --- | --- |
| Drives around a box dropped in its path | 119 of 120 goals over 24 tours round a 50 cm box, or a globe and a post. The one miss was a localization jump after it had arrived (below) | [Navigation runs](../results/README.md#navigation-nav), 6–8 December |
| Stops for a hand in front of the LiDAR | Both stacks stopped for a hand at about the distance they stop short of a wall: ours 6.5 cm at 0.2 m/s, Nav2's collision monitor about 3 cm (5.8 and 2.2 cm in the simulator) | [Pi setup, section 14](pi-setup.md#14-driving-to-goals-with-our-own-planner-and-follower) |
| What the LiDAR can't see | In 5 tours, the bumper hit a low object and stopped the robot; each time it backed up 10 cm and went round. One more tour on 6 December, not kept, gave up with `Blocked` after a hit | 6 December runs 02 and 04, 7 December runs 03–05 |
| Against Nav2, the yardstick | On goal 1, the only goal both started from the same place each time, ours took 24.4 s on average and Nav2 26.7 s; Nav2 failed goals 2 and 3 in all three tours round the globe | 7 December, runs 01–11 |

**Our stack on the robot as it changed,** on the room's goals with obstacles in the way:

| Runs | Change | Stopped from the goals (map pose) | Ended from the start mark (by hand) |
| --- | --- | --- | --- |
| 6 December, and 7 December 01–08 (12 tours) | Milestone 4's arrival, within 5 cm | 3.5–8.6 cm, 2.2–13.9° | 7–10 cm |
| 7 December, 12–14 | Arrives within 2 cm, and slows into the goal's heading | 0.4–4.4 cm, 0.1–3.8° | 4.7–6.7 cm |
| 7 December, 15–17 | Allows for the 90 ms its map pose lags; localization matches more often and more sharply | 1.1–2.6 cm, 0.0–0.9° | 3.6–4.5 cm |
| 7 December, 18–20 | Arrives within 1 cm | 0.2–2.8 cm, 0.2–0.6° | 2.5–3.0 cm |
| 8 December, 01–03 | Our EKF no longer moves a standing robot's position | 0.3–1.3 cm, 0.0–0.9° | 3.2 cm each time |

## What was built

**Avoidance** ([local_planner.hpp](../ros/robot_nav/include/robot_nav/local_planner.hpp)): the planner knows only the saved map, so each tick the follower checks pure pursuit's command against the LiDAR's echoes within 1.5 m, moved on by odometry since the scan. Each candidate is driven for 2 s within the ramp's limits. If pure pursuit's command keeps the bumper as far from every echo as the path itself is over the next 0.4 m, it's sent as is, so with nothing new in the way the robot drives as in milestone 4. Otherwise the follower picks from 105 speed and turn pairs, turning on the spot among them. Of those that keep 2.5 cm, it takes the one that gets furthest toward the first clear path point beyond what blocks the path, by the driving distance round the echoes. Ground within 10 cm of an echo counts up to 3 times its length, as in Nav2's costmap, so it gives obstacles room where there's space but takes a narrower gap rather than go far round. Getting no further along its path for 10 s drops the path with `Blocked`.

**Bumper back-up** ([bumper_recovery.hpp](../ros/robot_nav/include/robot_nav/bumper_recovery.hpp)): the LiDAR's plane is 15 cm up, so the bumper finds anything lower, and the Pico stops the motors. The follower then backs straight up 10 cm at 0.08 m/s, which the firmware allows with the bumper pressed, sends zero to clear the Pico's stop, and carries on. It remembers the bumper's front arc where it hit, on the map, and goes round it like an echo until the path ends.

**Our safety stop** ([safety_stop.hpp](../ros/robot_nav/include/robot_nav/safety_stop.hpp), [safety_stop_node.cpp](../ros/robot_nav/src/safety_stop_node.cpp)): the last guard before the wheels, between the follower's `cmd_vel_nav` and `/cmd_vel`. It sends zero instead of any command that would bring the bumper within 1 cm of an echo before the robot could stop, counting the scan's age and a period of driving on, then braking at 0.5 m/s². Reversing is checked behind, and turning on the spot always passes. It also stops the robot when the scan is over 0.5 s old, and 0.2 s after the follower falls silent while moving.

**Nav2's collision monitor, the yardstick** ([config/nav2.yaml](../ros/robot_description/config/nav2.yaml)): between Nav2's velocity smoother and `/cmd_vel`. Its approach zone, a 13.7 cm circle (the bumper and 1 cm, as ours), slows the robot to stay at least 1 s from touching anything the LiDAR sees.

**Clearances:** both stacks plan round the bumper's 12.7 cm radius. Ours keeps a 3 cm gap from walls in its plans, 18.2 cm from a wall cell's centre, the radius, the gap and half a 5 cm cell. Avoidance keeps 2.5 cm, and the safety stop 1 cm.

**Arriving on the goal** ([path_follower.hpp](../ros/robot_nav/include/robot_nav/path_follower.hpp)): the follower drives to within 1 cm of the goal, rolling on to about 3 mm short as it stops, then turns on the spot to the goal's heading. It slows as it nears the heading so the ramp's stop lands on it, and stops turning within 1°. Its map pose shows a turn about 90 ms late, so it steers by the heading the robot will have by then. Without that, it turned about 4° past.

**Localization and our EKF:** SLAM Toolbox now matches a scan every 20 cm or 11° of travel, rather than 50 cm or 29°, and matches more sharply ([pi-setup section 12](pi-setup.md#12-localizing-on-a-saved-map)). Replaying runs 12–14's recordings through it, the end pose came 2.3–3.1 cm from the hand measurement, against 3.8–4.9 cm. Our EKF's readings no longer correct the position's past ([milestone 2](milestone-2.md#changed-after-the-milestone)).

**A box only the simulator sees** ([tools/add_box.py](../tools/add_box.py), [sim.launch.py](../ros/robot_description/launch/sim.launch.py)): the simulator's LiDAR reads a copy of the map with a box drawn in, while both planners keep the clean one. Its own LiDAR read up to a cell long near corners, so [exact_scan.py](../tools/exact_scan.py) recasts each range from the map to 1 mm, with optional noise.

**Measuring tools:** [goal_runs.py](../tools/goal_runs.py) now waits until a stack is listening before its first goal. [standing_drift.py](../tools/standing_drift.py) checks how far the pose moved while the robot stood at each goal, against the scans. `ros2 run robot_ekf ekf_replay` replays a recording through our EKF offline ([pi-setup section 8](pi-setup.md#8-frames-wheel-odometry-and-the-ekf)).

## Tested in the simulator first

Before the robot drove, both stacks ran in the loopback simulator on the room's map: a clean tour, the box, a slalom, a passage walled off, starts 2 cm from a wall, a wall driven at by teleop, and a bumper hit. Ours reached every goal it could reach. On the walled-off goal it gave up with `Blocked` after 2.9 m, as it can't replan; Nav2 retried until the 90 s timeout. Nav2 missed two of the slalom's goals.

| Simulator | Ours | Nav2 |
| --- | --- | --- |
| Clean tour | 5 of 5, 103.0 s over 14.8 m; nearest a wall 5.6 cm | 5 of 5, 104.4 s over 14.9 m; 10.0 cm |
| Box tour | 5 of 5, 104.3 s over 15.1 m; 2.4 cm from the box, through the gap beside it | 5 of 5, 104.2 s over 15.4 m; 6.5 cm, round its other side |
| Teleop at a wall, 0.2 m/s | Stopped 5.8 cm short | 2.2 cm |

## How the two stacks differ

- **Going round.** Nav2 replans every second round what its costmaps see. Ours keeps its plan and steers round what's in the way, and gives up after 10 s without progress.
- **The gaps.** Nav2 failed goal 1 at the gap beside the box on 6 December, and goals 2 and 3 in all three tours round the globe on 7 December, and goal 5 once. Its path turns at a wall corner just past the gap above the globe, where Regulated Pure Pursuit's collision check found "collision ahead", until its controller gave up. Ours went through that gap, or the one below the globe, every time. This is Nav2 as configured for the yardstick, not tuned for the room.
- **How close.** Ours came within 3.0 cm of the globe, 5.3 cm of the post and 5.7 cm of a wall; Nav2 within 1.1 cm of the globe and 4.4 cm of the post.
- **Stopping short.** Ours plans its stop for the scan's age and brakes at 0.5 m/s², so it stops further out (6.5 cm against about 3 cm) and earlier than Nav2's collision monitor.
- **Where each stops.** Nav2 counts a goal reached within 5 cm and 14°, ours within 1 cm and 1°. Nav2 stopped 3.1–4.3 cm and 0.1–9.4° from its goals, ours, by the end, 0.3–1.3 cm and 0.0–0.9°. Ours is stricter by design, so the two aren't compared on this.

## What went wrong and what it taught

- **Too much clearance.** The first version kept paths 22.7 cm from a wall cell's centre. With odometry within 1% and the bumper only 0.7 cm wider than the deck, that was more than needed, and it was cut to a 3 cm real gap.
- **Stuck in front of the box.** Scored by straight-line progress toward the target, avoidance stopped in front of a box. Scoring by the driving distance round the echoes took it round.
- **The simulator's LiDAR read long.** Near corners it read up to a cell long, up to 3.8 cm, so the simulated robot came that much nearer than it saw. Ranges are now recast from the map.
- **The bumper back-up turned first.** When the bumper stopped the robot, the follower's ramp still thought it was driving at 0.2 m/s, and on its way to backing up it passed through zero. That zero cleared the Pico's stop early, and the robot turned on the spot near the object. The ramp now starts from still when the Pico stops the wheels.
- **The first goal went missing.** `goal_runs.py` sometimes sent its first goal before the stack's subscription had matched, and the goal was lost. It now waits for a listener.
- **The Pi ran out of memory building.** The first optimised build compiled a dozen files at once on 4 GB with no swap and stalled. One file at a time took 5 minutes.
- **Results overwritten.** Two runs saved under the same name on the Pi overwrote each other; the lost ones were rebuilt from the terminal output. Recordings and results are now named by date and run number, starting from 01 each day.
- **A 25 cm localization jump.** On 6 December the robot reached goal 3, then its map pose moved about 25 cm while it stood still, the whole of localization's search window, and the goal timed out. Localization corrected only every 50 cm or 29°, by up to 9 cm at a time; matching every 20 cm or 11° keeps each correction small.
- **Ending 7–10 cm from the mark.** About 4.5 cm of it was the follower stopping short, as it turned to the heading within 5 cm; localization added 3–6 cm in the same direction. The 2 cm, then 1 cm, arrival, the lag allowance and the localization settings brought it to about 3 cm.
- **Turning 4° past the heading.** The map pose shows a turn about 90 ms late, so the follower stopped turning late. It now steers by the heading the robot will have by then.
- **A standing robot's pose moved.** As our EKF learned the gyro's offset, it moved the position's past too, by up to 8.3 cm while the robot stood at a goal, and localization then corrected it back. It now leaves the position alone ([milestone 2](milestone-2.md#changed-after-the-milestone)).

## Tried and not kept

- **AMCL instead of SLAM Toolbox,** replayed offline on 7 December's first recordings and compared with a fit of each scan to the map. Tuned, it was nearer at the median (3.9 cm against SLAM Toolbox's 4.6 cm) but further off at worst (10.2 cm against 8.2 cm): no clear win. Tuning SLAM Toolbox was kept instead.
- **More room round obstacles.** Counting ground near an echo up to 6 times its length, rather than 3, sent the simulated robot the long way round the box after it had seen only part of the gap beside it: 114.5 s against 102.7 s.

## Not done yet

- **Replanning round what it finds.** Our stack steers round obstacles along its plan, but never plans again, so a way that's shut ends in `Blocked`. That belongs to milestone 6, with the live map.
- **A wider remembered bump.** After a hit, the robot remembers a strip about 19 cm wide in front of it, so a wider low object can block it again. Possibly why one tour on 6 December gave up after a hit.
- **The last 3 cm.** By hand, the robot ends about 3 cm ahead of the mark each time, the same each tour, so it's a fixed offset in localization, under a map cell, rather than noise.
- **A standing robot's heading** creeps by up to 0.6° while our EKF learns the gyro's offset, until localization's next match takes it up.
- **The planner's first path can be lost.** In the simulator, the planner sometimes published its first path before the follower had subscribed, and the follower never got it.
- **Teleop through our safety stop stutters.** A held key repeats only after about half a second, and the safety stop zeroes the wheels 0.2 s after the last command. Driving by the follower, at 20 commands a second, never does.
- **Nav2 untuned.** Its failures at the gaps are results for the yardstick, not fixed.

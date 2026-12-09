# Milestone 6: Explore

In progress, 9 December 2026. Our stack now explores on its own. Started in a room with no map, it turns round on the spot, then drives from frontier to frontier, the edges of what SLAM Toolbox has mapped, until none is left, and returns to where it started. In the simulator, on three worlds made from the room's map, it mapped 95.4–95.7% of the floor and came back to within 1 cm of its start, in 2–4 minutes. The whole demo has run there, with a box dropped in its way and a destination clicked at the end. The robot session and the filmed take are next.

**Done when** ([build plan](build-plan.md)): the final demo runs start to finish, in one unedited take:

| Demo step | In the simulator | On the robot |
| --- | --- | --- |
| 1. Placed in a room it has never seen | SLAM Toolbox starts from nothing, on worlds made from the room's map | Not yet |
| 2. Explores on its own and builds the map | 95.4–95.7% of the floor mapped; walls within a cell of the world's (median 2.3–2.8 cm, cell centre to cell centre) | Not yet |
| 3. Picks unexplored regions and chooses where to go | 10–13 frontier goals a run, each the cheapest frontier to reach, shown on `/frontiers` | Not yet |
| 4. Avoids an obstacle placed in its path mid-run | A 30 cm box dropped 0.8 m ahead on its path: it went round it, and replanned twice once SLAM had mapped it | Not yet |
| 5. Finishes exploring and returns to its start | Every run, within 1.0 cm of the true start | Not yet |
| 6. Drives to a destination clicked on the map | Reached 2.5 m away in 15.4 s, ending 0.5 cm and 1.8° from it | Not yet |

## What was built

**Frontiers** ([frontiers.hpp](../ros/robot_nav/include/robot_nav/frontiers.hpp)): on each map, the free cells beside unmapped ones, in clusters of at least 6 cells (30 cm); smaller ones are mostly the ragged edges of walls. SLAM's rays leave unmapped specks in open floor, each of which would become an obstacle the robot's size, so an unmapped cell with at least 5 free neighbours of its 8 counts as floor, for planning too. Each frontier's goal is the cell within 50 cm of it that the robot reaches most cheaply: a new pass of our A*, `costs_from`, gives every cell's cost from the robot, so exploring reaches exactly what planning can.

**The explorer** ([explorer.hpp](../ros/robot_nav/include/robot_nav/explorer.hpp)): first three turns of 120° on the spot, as one spot isn't enough to start from; then the cheapest frontier's goal, kept until the frontier goes, or the follower reaches or drops the goal. Each place is tried once: a frontier's goal looks past places already reached or dropped, so a frontier still there after a visit, seen past a corner, gets a goal further along it, and one the LiDAR can't clear, under a sofa, is left. Once two maps in a row offer nothing, or after 15 minutes, it goes back to where it started. Frontiers more than 8 m from the start are left, in case a door's open. Everything is in metres, as SLAM's grid moves and grows with each map.

**The planner explores** ([planner_node.cpp](../ros/robot_nav/src/planner_node.cpp)), with `robot_nav.launch.py explore:=true`: it hosts the explorer, so one node owns the map, the grid and the goal, and a goal is never chosen on one map and refused on the next. It shows the frontiers and goals on `/frontiers` in RViz. A goal sent from RViz ends exploring, which is the demo's last click. With or without exploring, on each new map it plans again from the robot, and sends the new path if the old one is now shut or the new one costs at least 0.5 less (about 0.5 m of open floor); near-equal ways don't swap. `/plan` is now latched, as `/map` is, so a follower that starts late still gets the current path.

**The follower reports** ([follower_node.cpp](../ros/robot_nav/src/follower_node.cpp)): each goal it reaches on `goal_reached`, and each it drops (`Blocked`, or a Pico stop) on `goal_dropped`. A new path to the same goal is a replan: it keeps the bumper hits it remembers, any back-up under way, and the time it's been without headway, now counted as what's left of the path not getting shorter, so a stuck robot still gives up while replans come every 2 s.

**Mapping settings** ([slam.yaml](../ros/robot_description/config/slam.yaml)): a scan added every 25 cm or 14° rather than 50 cm or 29°, the map every 2 s rather than 5, and sharper matching, as localization's.

**A simulator that explores** ([sim.launch.py](../ros/robot_description/launch/sim.launch.py) `explore:=true`): SLAM Toolbox maps from the simulated LiDAR and publishes `map → odom`, in place of the simulator. [exact_scan.py](../tools/exact_scan.py) now publishes the C1's 720 beams, as SLAM Toolbox checks a scan's shape, each cast cell by cell to exactly where it enters a wall, to 12 m, in 2.5 ms a scan; RViz's **Publish Point** drops a 30 cm box where it's clicked. A saved map is open to unmapped space wherever the LiDAR saw past something, where a simulated robot would drive off into nothing, so [seal_map.py](../tools/seal_map.py) makes unmapped space wall.

**Measuring:** [map_compare.py](../tools/map_compare.py) fits an explored map onto a reference by its walls, then gives the share of the reference's floor it knows and how far its walls lie from the reference's.

## Tested in the simulator

Three worlds from the room's map, sealed: the room; the room with a wall across its southern part, leaving a 70 cm doorway into it; and the room with that part filled in but for an L-shaped corridor, 60 cm wide, whose end can't be seen from its entrance. Odometry and the LiDAR are exact there, so these test the choices, not the mapping.

| World | Time | Path driven | Goals | Floor mapped | Walls from the world's | Ended from the start |
| --- | --- | --- | --- | --- | --- | --- |
| Room | 135 s | – | 10 | 95.7% | median 2.8 cm, 95% within 5.6 cm | 0.6 cm (map pose) |
| Two rooms | 214 s | 27.8 m | 13 | 95.4% | median 2.5 cm, 95% within 5.7 cm | 0.6 cm |
| Dead end | 188 s | 24.2 m | 13 | 95.7% | median 2.4 cm, 95% within 5.6 cm | 0.3 cm |
| Room, with a box dropped and a destination at the end | 167 s | 23.9 m with the destination | 11 | 95.8% | median 2.9 cm, 95% within 5.7 cm | 1.0 cm, 1.6° |

Times run from the first turn to `Explored, and back at the start`. The floor left unmapped is in the shadows of thin walls and furniture, where no ray reaches from anywhere the robot can stand. Wall distances are from cell centre to cell centre, and SLAM's grid is offset from the world's by part of a cell, so they can't read much below 2.5 cm.

## What went wrong and what it taught

- **Turning back short of a frontier.** At first the explorer moved on once the robot was within 40 cm of its goal, to save slowing down. In the room, a frontier ran 3 m up a narrow lobe, and its goal was the nearest place within 50 cm of it: turning back 40 cm short, the robot never saw into the lobe, the goal counted as tried, and the lobe was left: 89% of the floor. It now drives to each goal (the frontier usually goes first), and a frontier's goal looks past places tried: 95.7%.
- **The first turn lost.** The planner sent its first turn before the follower was listening, and exploring never started: milestone 5's lost first path, back. Waiting for a subscriber didn't fix it, as the recorder counts as one; `/plan` is now latched.
- **SLAM Toolbox never activated.** Its launch configures it, then activates it once configured; started alongside the whole simulator, the reply to the first was once lost, and there was no map. The simulator now starts it last, and `ros2 lifecycle set /slam_toolbox activate` starts it by hand ([pi-setup section 10](pi-setup.md#10-mapping-with-slam-toolbox)).

## Not done yet

- **The robot session:** exploring the real room, with a few things moved, against its saved map from 29 November ([pi-setup section 15](pi-setup.md#15-exploring-a-room)), watching the Pi's CPU with SLAM mapping every 2 s.
- **The filmed take,** start to finish, unedited.
- **Ray shadows:** floor behind thin furniture, seen past only from where the robot can't stand, stays unmapped.

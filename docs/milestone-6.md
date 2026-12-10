# Milestone 6: Explore

In progress, 10 December 2026. Our stack now explores on its own. Started in a room with no map, it drives from frontier to frontier, the edges of what SLAM Toolbox has mapped, until none is left, and returns to where it started. In the simulator, on three worlds made from the room's map, it mapped 95.4–95.7% of the floor and came back to within 1 cm of its start, in 2–4 minutes. The whole demo has run there, with a box dropped in its way and a destination clicked at the end. On the robot, on 9 December, it explored the real room in 6 min 40 s, mapped 97.0% of its floor, came back to 1.5 cm from its start mark, and then drove to a clicked destination. Ten of its 28 goals lay past ledges below the LiDAR's plane, which it found only with its bumper. It now keeps each bumper hit as a wall, and a second run left both ledges after 5 hits, with no goal dropped, but then couldn't plan its way back from a gap beside the couch: the planner kept more room from walls than the robot needs. Keeping less, run 06 explored the room in 4 min 23 s, mapped 97.2% of its floor, went round a box put on its path, and came back to 0.2 cm from its start mark. In a second, larger room it had never been in, it explored for 11 min 17 s and came back to 1 cm from its mark. By 232 s it had mapped all the floor it could reach, and it spent 418 s more on furniture and windows a few rays got into. It now leaves those, and cruises at 0.4 m/s rather than 0.2 where there's room: in the simulator, a world that leaks rays as that room does takes under 2 minutes, against 13½. On the robot, on 10 December, it explored the first room twice, in 88 and 85 s, and ended exactly on its start mark both times. The filmed take is next.

**Done when** ([build plan](build-plan.md)): the final demo runs start to finish, in one unedited take:

| Demo step | In the simulator | On the robot |
| --- | --- | --- |
| 1. Placed in a room it has never seen | SLAM Toolbox starts from nothing, on worlds made from the room's map | SLAM Toolbox started from nothing, in the room with its furniture moved since its map of 29 November, and in a second room it had never been in (run 07) |
| 2. Explores on its own and builds the map | 95.4–95.7% of the floor mapped; walls within a cell of the world's (median 2.3–2.8 cm, cell centre to cell centre) | 97.2% of the room's floor mapped, in 4 min 23 s and 29.4 m (run 06); walls that didn't move within a cell or two of the room's map |
| 3. Picks unexplored regions and chooses where to go | 10–13 frontier goals a run, each the cheapest frontier to reach, shown on `/frontiers` | 27 frontier goals (run 06): 13 reached, 12 left as their frontiers went or a bumper hit shut them off, 2 dropped past a ledge below the LiDAR's plane |
| 4. Avoids an obstacle placed in its path mid-run | A 30 cm box dropped 0.8 m ahead on its path: it went round it, and replanned twice once SLAM had mapped it | A box put on its path (run 06): it went round it at once, and replanned round it when SLAM Toolbox mapped it 5 s later |
| 5. Finishes exploring and returns to its start | Every run, within 1.0 cm of the true start | Exactly on the start mark, by hand, twice (10 December) |
| 6. Drives to a destination clicked on the map | Reached 2.5 m away in 15.4 s, ending 0.5 cm and 1.8° from it | Reached in run 02; clicked after the recording stopped, so not measured |

## What was built

**Frontiers** ([frontiers.hpp](../ros/robot_nav/include/robot_nav/frontiers.hpp)): on each map, the free cells beside unmapped ones, in clusters of at least 6 cells (30 cm); smaller ones are mostly the ragged edges of walls. SLAM's rays leave unmapped specks in open floor, each of which would become an obstacle the robot's size, so an unmapped cell with at least 5 free neighbours of its 8 counts as floor, for planning too. Each frontier's goal is the cell within 50 cm of it that the robot reaches most cheaply, of those it could drive straight on into it from, taking unmapped space as floor: a new pass of our A*, `costs_from`, gives every cell's cost from the robot, so exploring reaches exactly what planning can.

**The explorer** ([explorer.hpp](../ros/robot_nav/include/robot_nav/explorer.hpp)): the cheapest frontier's goal, kept until the frontier goes, the robot is within 15 cm of it, or the follower drops it. It never turns on the spot to look, as the LiDAR sees all round. Each place is tried once: a frontier's goal looks past places already reached or dropped, so a frontier still there after a visit, seen past a corner, gets a goal further along it, and one the LiDAR can't clear, under a sofa, is left. Once four maps in a row, 4 s, offer nothing, or after 15 minutes, it goes back to where it started; if it can't, it tries again on each map for up to a minute, without the walls where the bumper hit, as a foot that's moved since can have made one. Frontiers more than 8 m from the start are left, in case a door's open. Everything is in metres, as SLAM's grid moves and grows with each map.

**The planner explores** ([planner_node.cpp](../ros/robot_nav/src/planner_node.cpp)), with `robot_nav.launch.py explore:=true`: it hosts the explorer, so one node owns the map, the grid and the goal, and a goal is never chosen on one map and refused on the next. It shows the frontiers and goals on `/frontiers` in RViz. A goal sent from RViz ends exploring, which is the demo's last click. With or without exploring, on each new map it plans again from the robot, and sends the new path if the old one is now shut or the new one costs at least 0.5 less (about 0.5 m of open floor); near-equal ways don't swap. `/plan` is now latched, as `/map` is, so a follower that starts late still gets the current path.

**The follower reports** ([follower_node.cpp](../ros/robot_nav/src/follower_node.cpp)): each goal it reaches on `goal_reached`, each it drops (`Blocked`, or a Pico stop) on `goal_dropped`, and each bumper hit on `bumper_hits`, which the planner keeps as a wall (the ledges, below). A new path to the same goal is a replan: it keeps the time it's been without headway, now counted as what's left of the path not getting shorter, so a stuck robot still gives up while replans come every second. Bumper hits are remembered until it drops a path.

**Mapping settings** ([slam.yaml](../ros/robot_description/config/slam.yaml)): a scan added every 20–30 cm (about 1 m by default), the map every second rather than every 5, and sharper matching, as localization's. Turning on the spot adds no scan, whatever `minimum_travel_heading` says: SLAM Toolbox checks the distance first, unless `check_min_dist_and_heading_precisely`. With that, replaying run 07's scans made the walls 40% thicker and turned the map 3°, as each scan is smeared while turning.

**A simulator that explores** ([sim.launch.py](../ros/robot_description/launch/sim.launch.py) `explore:=true`): SLAM Toolbox maps from the simulated LiDAR and publishes `map → odom`, in place of the simulator. [exact_scan.py](../tools/exact_scan.py) now publishes the C1's 720 beams, as SLAM Toolbox checks a scan's shape, each cast cell by cell to exactly where it enters a wall, to 12 m, in 2.5 ms a scan; RViz's **Publish Point** drops a 30 cm box where it's clicked. A saved map is open to unmapped space wherever the LiDAR saw past something, where a simulated robot would drive off into nothing, so [seal_map.py](../tools/seal_map.py) makes unmapped space wall.

**Trying it out:** [sim_explore.py](../tools/sim_explore.py) explores worlds in that simulator, start to finish and several at once, and scores each run. [leaky_map.py](../tools/leaky_map.py) makes a world whose furniture is hollow and whose walls have gaps, as real rooms' do to a LiDAR ([pi-setup section 15](pi-setup.md#15-exploring-a-room)).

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

On 10 December, before and after the fixes and the faster cruise below, by `sim_explore.py`. All of it mapped 99.7–100% of the floor the robot can reach; retraced is the share of the way within 25 cm of where it had been.

| World | Time, before | After | Path, before | After | Retraced, before | After |
| --- | --- | --- | --- | --- | --- | --- |
| Run 07's room, leaking (`leaky_map.py`), twice after | 806 s | 105 and 110 s | 96.3 m | 25.9 and 26.2 m | 36% | 3% |
| Room | 142 s | 52 s | 15.5 m | 10.5 m | 17% | 5% |
| Two rooms | 218 s | 45 s | 26.8 m | 8.8 m | 32% | 0% |
| Dead end | 204 s | 82 s | 27.0 m | 15.5 m | 30% | 3% |

With faster turns on the spot and full speed in less room (below), they took 94 s (once), 46, 44 and 73 s.

Cruising at 0.4 m/s, five 30 cm boxes dropped 0.45–0.8 m ahead, centre to centre, were passed with 3.6–13.5 cm to spare; the nearest two, about 17 cm in front of the bumper, tripped the safety stop first. The room's five-goal tour took 76.7 s.

## Tested on the robot

9 December 2026, runs 02, 03 and 06 ([results](../results/README.md#exploring-maps)): the room mapped on 29 November, with the couch and other furniture moved since and a box put in the robot's way mid-run. SLAM Toolbox started from nothing on the start mark each time. Runs 04 and 05 weren't kept; 05's battery ran low after 92 s.

| Run | Time | Path driven | Goals | Floor mapped | Fitted onto the room's map | Ended from the start mark |
| --- | --- | --- | --- | --- | --- | --- |
| 9 Dec 02 | 399 s | 46.9 m | 28: 14 reached, 4 left, 10 dropped | 97.0% | 0.8 and 0.2 cm, 1.67° | 1.5 cm, by hand |
| 9 Dec 03, bumper hits kept as walls | 260 s to `No frontier left` | 29.7 m | 24: 16 reached, 8 left, none dropped | 97.0% | 3.4 and 1.0 cm, 5.55° | Didn't get back |
| 9 Dec 06, less room kept from walls, 20 cm back-ups | 263 s | 29.4 m | 27: 13 reached, 12 left, 2 dropped | 97.2% | 1.2 and 1.1 cm, 1.62° | 0.2 cm, by hand |
| 9 Dec 07, a second room, about 11 by 12 m | 677 s | 94.2 m | 52: 34 reached, 17 left, 1 dropped | 51 m², no earlier map | No earlier map | 1 cm, by hand |
| 10 Dec 01, leaving what it can't reach, at up to 0.4 m/s | 88 s | 16.0 m | 14, none dropped | 92.1% | 1.1 and 0.5 cm, 1.65° | Exactly on it, by hand |
| 10 Dec 02, the same | 85 s | 16.7 m | 10, none dropped | 96.1% | 7.3 and 28.0 cm, 3.22° | Exactly on it, by hand |

Times run from the first turn on the spot. Goals left are those whose frontier went, or that a bumper hit shut off, before the robot got there.

![The map explored on 9 December, run 02, fitted onto the room's map from 29 November](../results/maps/2026-12-09-explore-02.png)

- **The map:** the walls that didn't move lie within a cell or two of the room's map (blue). The 30% of the explored wall cells more than 15 cm from any of the room's (orange) are the furniture moved since, the box, and the hallway past the map's edge; `map_compare.py`'s wall distances, median 6.5 cm and 95% within 56.4 cm, measure those, not the mapping.
- **SLAM Toolbox kept up** with a map every 2 s: 2.00 s apart, 2.10 s at most, over the run's 200 maps. The Pi's CPU wasn't measured.
- **Back at the start,** 1.5 cm from the mark by hand, nothing to the side; then a destination clicked in RViz was reached.
- **The ledges:** 10 of the 28 goals, 3.3 of the 6.7 minutes and 16 bumper hits went on two places past ledges below the LiDAR's plane (the crosses): the hallway, and the room's lower part.
- **Run 03, with bumper hits kept as walls:** 5 hits in all, 4 across the way into the room's lower part in 17 s and 1 at the hallway, and each place was left once shut; no goal was dropped, and exploring took 260 s against 389 s. The map's 5.55° turn from the room's is partly its start: the robot's heading on the map began at −3°.
- **Run 03 didn't get back:** see the clearance, below. A destination clicked afterwards couldn't plan either; carried into open floor by hand, the robot stayed in the gap on the map, as its wheels hadn't turned, and SLAM Toolbox, mapping, doesn't place a robot that's been carried.

![The map explored on 9 December, run 03, with the bumper hits](../results/maps/2026-12-09-explore-03.png)

![The map explored on 9 December, run 06, with the bumper hits](../results/maps/2026-12-09-explore-06.png)

- **Run 06 got back,** 0.2 cm from the mark by hand, nothing to the side, 11 s after `No frontier left`. Its walls lie from the room's map's as run 02's do: median 5.7 cm, 95% within 52.5 cm, mostly the furniture moved. No destination was clicked.
- **The box,** put down about 0.4 m ahead on its path 162 s in: the follower went round it from the LiDAR at once, SLAM Toolbox mapped it 5 s later and the planner replanned round it, and the robot reached that goal 13 s after the box went down.
- **Bumper hits:** 4 (the triangles), three at the ledge into the room's lower part and one at the hallway. Of the 2 goals dropped, one went after 10 s without headway past the ledge (the cross), and one as the last hit shut its way. Three back-ups measured 20.2 cm by odometry, the fourth 3.5 cm (see the back-ups, below).
- **The Pi kept up:** a map every 2.00 s, 2.09 s at most, over 131 maps. Just after the run, `top` showed it 93% idle, with a load of 0.30 of its 4 cores over the five minutes the run took.
- **Run 07, a second room** it had never been in, about 11 by 12 m, with people walking about: it explored for 11 min 17 s over 94.2 m and came back to 1 cm from its mark by hand. Of its 52 goals, 34 were reached, 17 left and 1 dropped, after 10 s without headway near something low that the bumper hit twice; both back-ups measured 21 cm by odometry. It mapped 51 m² of floor, accurate by eye; there's no earlier map of this room to compare it with. SLAM Toolbox kept to a map every 2.00 s (2.10 s at most), and the battery went from 11.81 V to 11.65 V. From 232 s on, its trips were for floor it couldn't reach (below). There was no box and no destination.

![The map explored on 10 December, run 02](../results/maps/2026-12-10-explore-02.png)

- **10 December, runs 01 and 02:** back in the first room, it explored in 73 and 72 s, against run 06's 252 s, and ended exactly on the mark both times, with no bumper hit and no goal dropped. The maps show walls across the room's lower part and most of the hallway, the two places past ledges, that weren't there before, so there was less to explore and less of 29 November's floor to map. Run 02's map fits 28 cm off, probably as the robot's nodes weren't restarted after run 01, so it began where run 01's odometry had got to.
- **Little of it wasted:** run 01 had mapped all the floor it could reach by 54 s, and run 02 99.5% by 46 s and all by 72 s. Run 07 had by 232 s, of 650.
- **Faster, where there was room:** it held 0.4 m/s when asked to, but that was 9 and 14% of the time. There was typically 16 cm beside its path, where full speed needed 20, and turning on the spot took another 25 and 18%. It now needs 15 cm, and turns on the spot at up to 1.5 rad/s rather than 1, getting there at 4 rad/s² rather than 2. Not yet tried on the robot.

## What went wrong and what it taught

- **Turning back short of a frontier.** At first the explorer moved on once the robot was within 40 cm of its goal, to save slowing down. In the room, a frontier ran 3 m up a narrow lobe, and its goal was the nearest place within 50 cm of it: turning back 40 cm short, the robot never saw into the lobe, the goal counted as tried, and the lobe was left: 89% of the floor. It now drives to each goal (the frontier usually goes first), and a frontier's goal looks past places tried: 95.7%.
- **The first turn lost.** The planner sent its first turn before the follower was listening, and exploring never started: milestone 5's lost first path, back. Waiting for a subscriber didn't fix it, as the recorder counts as one; `/plan` is now latched.
- **Ledges the LiDAR can't see.** On the robot, 10 of 28 goals lay past two ledges below the LiDAR's plane, which sees the floor beyond, so the map showed it open. Each time, the bumper hit, the robot backed up and tried round it, and after 10 s without headway dropped the goal; but a dropped goal rules out only 50 cm round it, so the next was 50 cm further along the same frontier, until none was left: 3.3 of its 6.7 minutes. The follower kept each hit only until its next goal, and the planner never heard of it. Now the follower sends each hit on `bumper_hits`, and the planner keeps it as a wall: on the next map, a path through it is planned round, and frontiers it shuts off are left at once. As that new goal can now come while the robot is still backing up, a new path no longer cuts a back-up short. In the simulator, one hit sent into the two rooms' 70 cm doorway just after the robot turned round shut it: the robot never went through, the far room's frontiers were left at once, with no goal dropped, and it was back at the start in 148 s against 214 s, having mapped 94.4% of the floor against 95.4%, as it saw most of the far room through the doorway. On the robot, run 03 left both places after 5 hits, and run 06 after 4.
- **Too much room kept from walls.** The planner kept paths 18.2 cm from wall cells' centres: the robot's 12.7 cm radius, the follower's 3 cm margin, and half a 5 cm cell for where in its cell a wall lies. Run 03 ended its exploring in the 40 cm gap between the couch and the wall, and as SLAM sharpened the map, no way from there back to the start kept 18.2 cm: the gap closed at its far end, and the way below the couch narrowed to a single diagonal step between two cells, which A* doesn't take, as it never cuts a corner. The robot had driven both. It gave up 4 s later, after three tries that couldn't plan. The planner now keeps 15.7 cm, the radius and the follower's margin: the half cell shut gaps the robot drives through, and the follower sees in the LiDAR where in its cell a wall really lies. Paths still keep to open space where there is some, as cells nearer a wall than 35 cm cost more. Going back, the explorer now tries again on each map for a minute, so a person in a doorway doesn't end it. Planned again on run 03's maps, both the return and the click find a way. In the simulator's room it mapped 95.7% of the floor, as before, with no goal dropped, and came back to 0.5 cm of the start in 156 s against 135 s. On the robot, run 06 came back to 0.2 cm from the mark.
- **Back-ups cut short.** In run 03, two of the five back-ups after a bumper hit ended after 1 cm rather than 10. The follower measured how far it had backed on the map, and at the moment of the first hit SLAM Toolbox corrected the robot's map pose by 14 cm, which counted as backed up; the other ended as a new map came. It now measures by odometry, which doesn't jump, and backs up 20 cm, leaving twice the local planner's 10 cm of room between the bumper and the hit. In run 06, three back-ups measured 20.2 cm; the fourth ended at 3.5 cm, as its hit shut the only way to its goal, the planner sent an empty path, and the follower ended the back-up with the path. A back-up now outlasts its path. Not yet tried on the robot.
- **A low battery.** Run 05's battery ran low after 92 s, and the Pico stopped the motors until it's charged. The follower dropped each goal at once, and as a dropped goal counts as tried, the explorer went through every frontier in a second, then couldn't drive back. A goal dropped while the Pico reports a low battery now ends exploring, with `Battery low: stopped exploring`. In the simulator, with `low battery` published mid-run, one goal was dropped and exploring stopped. Not yet tried on the robot.
- **Exploring what it can't reach.** In run 07, the last 418 of its 650 s of exploring found no floor the robot could reach. A frontier's goal was the nearest cell within 50 cm, whatever lay between. A few rays get into furniture and out of windows, so there were frontiers there, and it drove up to the outside, saw nothing new, counted that place as tried, and went on to the next 50 cm along, all round each piece of furniture. The frontier within reach was behind a wall at 34 of its 52 goals. A frontier now needs somewhere the robot could drive straight on into it from; on run 07's maps, that leaves none after 232 s. The simulator's worlds never showed it, as their furniture was solid; one that leaks did, at 772 s of exploring.
- **Leaving a frontier half done.** The explorer chose its next goal from frontiers found before it counted the one it had just reached as tried, so that frontier's goal was still where it stood, and it set off for another, to come back later. It now waits for the next map, a second on at most, which looks further along. It also no longer stops, turns and settles at each goal: the map changes the goal on the way.
- **Stranded on the way back.** If a map shut the way while it drove back, the planner stopped the robot but didn't tell the explorer, which waited for a result that never came. Walled in on its way back in the simulator, it now goes on 1 s later.
- **SLAM Toolbox never activated.** Its launch configures it, then activates it once configured; started alongside the whole simulator, the reply to the first was once lost, and there was no map. The simulator now starts it last, and `ros2 lifecycle set /slam_toolbox activate` starts it by hand ([pi-setup section 10](pi-setup.md#10-mapping-with-slam-toolbox)).

## Not done yet

- **On the robot:** the faster turns, and full speed with 15 cm of room. The bumper hasn't hit anything at 0.4 m/s yet either.
- **The filmed take,** start to finish, unedited, with a destination clicked at the end, which run 06 didn't have.
- **Ray shadows:** floor behind thin furniture, seen past only from where the robot can't stand, stays unmapped.

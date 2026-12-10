# Autonomous Mobile Robot

A small differential-drive robot, with its software written layer by layer: motor firmware, wheel odometry and an EKF, LiDAR mapping, path planning, obstacle avoidance and frontier exploration. The goal is one unedited take where the robot maps a room it has never seen, then drives to any point clicked on the map.

It runs ROS 2 Jazzy on a Raspberry Pi 5, with a Raspberry Pi Pico 2 W handling motor control and an RPLIDAR C1 for mapping.

## Status

As of 8 December 2026:

- **Parts:** ordered and received.
- **Simulation:** ROS 2 Jazzy, Gazebo and Nav2 run under WSL2. The Nav2 TurtleBot demo reaches its goals at about real time.
- **Hardware:** every part passed its [bench tests](docs/bench-tests.md). The robot is built and drives on the floor on its own battery: PID speed control with bumper, low-battery, stall and watchdog stops on the Pico, and ROS 2 on the Pi, which powers itself off when the battery runs low.
- **Milestones:** [milestone 1](docs/milestone-1.md) (drive it), [milestone 2](docs/milestone-2.md) (know where it is), [milestone 3](docs/milestone-3.md) (see), [milestone 4](docs/milestone-4.md) (go places) and [milestone 5](docs/milestone-5.md) (don't hit things) are finished, and [milestone 6](docs/milestone-6.md) (explore) is under way: after a 1 m square, the robot's own EKF knows where it ended to within 0.2–0.9° and 8–15 mm over three days; its first map of a room, from the LiDAR and SLAM Toolbox, matches a tape measure to within 4 cm; and our own A* planner and pure-pursuit follower drive it to five goals across that room within 1% of Nav2's time and path length, and now go round what isn't on the map: 119 of 120 goals over 24 tours with obstacles in the way, by the last tours stopping within 1.3 cm and 0.9° of each goal. It now explores a room it has no map of and comes back to its start: in the simulator, mapping about 96% of the floor, and in the real room, 97% in under 5 minutes, going round a box put on its path, and since, at up to twice the speed, in a minute and a half, ending exactly on its start mark. Each milestone ends with a measurement written up in this repo.

## Documents

- [build-plan.md](docs/build-plan.md): the final demo, milestones, schedule, computing setup, safety and risks
- [parts-list.md](docs/parts-list.md): exact parts and prices, compatibility checks and wiring
- [bench-tests.md](docs/bench-tests.md): step-by-step checks for each part, with results
- [pi-setup.md](docs/pi-setup.md): ROS 2 on the robot's Pi, the Pico's USB link, and networking with the laptop
- [milestone-1.md](docs/milestone-1.md): milestone 1 write-up: speed control, safety stops and teleop, with measurements
- [milestone-2.md](docs/milestone-2.md): milestone 2 write-up: wheel odometry, our EKF against robot_localization, and the square tests
- [milestone-3.md](docs/milestone-3.md): milestone 3 write-up: the LiDAR and its mount, the laser's frame, and the first map checked with a tape measure
- [milestone-4.md](docs/milestone-4.md): milestone 4 write-up: localizing on a saved map, Nav2 as the yardstick, and our own A* planner and pure-pursuit follower driven against it
- [milestone-5.md](docs/milestone-5.md): milestone 5 write-up: local avoidance, the bumper back-up and our safety stop, against Nav2's collision monitor, and arriving within a centimetre
- [milestone-6.md](docs/milestone-6.md): milestone 6, in progress: frontier exploration, replanning as the map grows, a simulator that explores, and the first exploration of the real room
- [results/](results/README.md): test data, logs and charts, such as PID step responses
- [tools/](tools/): helper scripts, such as `plot_pid.py` for charting a PID log

## Tests

Every suite runs on GitHub on each push ([tests.yml](.github/workflows/tests.yml)). To run them yourself:

- Firmware logic, on the laptop (needs `libgtest-dev`): `cmake -S firmware/tests -B firmware/tests/build && cmake --build firmware/tests/build && ctest --test-dir firmware/tests/build`
- Python tools (needs `python3-numpy`, `python3-matplotlib`, `python3-yaml` and `python3-pytest`; the tools that read recordings also need ROS 2 sourced): `python3 -m pytest tools/tests`
- ROS packages: `colcon test` from `~/robot_ws`, as in [pi-setup.md](docs/pi-setup.md) section 2.

# Autonomous Mobile Robot

[![Tests](https://github.com/Mathieu-py/autonomous-robot/actions/workflows/tests.yml/badge.svg)](https://github.com/Mathieu-py/autonomous-robot/actions/workflows/tests.yml)

A small robot that explores a room it has never seen, maps it, and returns to where it started. It can then drive to any point clicked on the map.

It runs ROS 2 Jazzy on a Raspberry Pi 5, with a Raspberry Pi Pico 2 W controlling the motors and an RPLIDAR C1 for mapping. The chassis is 3D-printed, and most of the software is written from scratch, from the motor firmware to choosing where to explore next.

![Map of a room with several connecting areas, its walls drawn in blue and orange over shaded floor](results/exploration/2026-12-10-run08-second-room.png)

*A map the robot made on its own in 2 min 36 s. Blue walls match the map it made the day before, and orange ones don't. The title's 90.1% counts floor seen through windows, which the robot can't reach.*

## Results

Each milestone ends with a measurement. The first five are finished; for the sixth, an unedited video of the whole demo is next.

| Milestone | Result |
| --- | --- |
| [1. Drive](docs/milestone-1.md) | Each wheel holds 1.000 rev/s, overshooting by no more than one encoder step (1%) |
| [2. Know where it is](docs/milestone-2.md) | After a 1 m square, its EKF is off by 8–15 mm and 0.2–0.9° on average; the standard `robot_localization` package by 16–25 mm and 0.8–1.3° |
| [3. Map a room](docs/milestone-3.md) | Five distances on its first map agree with a tape measure to within 4 cm |
| [4. Drive to a goal](docs/milestone-4.md) | Five goals in 122.9 s, against 122.0 s for Nav2, the standard ROS 2 navigation stack (one run each) |
| [5. Avoid obstacles](docs/milestone-5.md) | 119 of 120 goals reached around obstacles missing from its map; Nav2, not tuned for the room, reached 12 of 20 |
| [6. Explore](docs/milestone-6.md) | Mapped all 35.6 m² it could reach of the room above, and stopped within 2 cm of its start |

## What's written here

| Part | Written for this project | Reused |
| --- | --- | --- |
| Motor control | Speed control, safety stops, the link to ROS | Pico SDK, Raspberry Pi's encoder counter |
| Localization | Wheel odometry, EKF | SLAM Toolbox |
| Mapping | – | SLAM Toolbox, Slamtec's LiDAR driver |
| Navigation | A* planner, path follower, obstacle avoidance, safety stop | – |
| Exploration | Frontier explorer | – |

`robot_localization` and Nav2 are used only for comparison.

## How it works

```mermaid
flowchart LR
    pico["Pico 2 W<br>motors, encoders, IMU"] <-->|USB| bridge[pico_bridge]
    bridge -->|wheels| odometry[wheel_odometry]
    bridge -->|gyro| ekf[robot_ekf]
    odometry --> ekf
    ekf -->|pose| slam[SLAM Toolbox]
    lidar[RPLIDAR C1] -->|scans| slam
    slam -->|map| planner["planner<br>and explorer"]
    planner -->|path| follower["follower<br>and avoidance"]
    lidar -->|scans| follower
    follower -->|speed| safety[safety stop]
    safety -->|speed| bridge
```

## Repository

| Folder | Contents |
| --- | --- |
| [firmware/](firmware/) | The Pico's C++ firmware |
| [ros/](ros/) | Five ROS 2 packages: the Pico bridge, wheel odometry, the EKF, navigation, and the robot's description and launch files |
| [tools/](tools/) | Python scripts for measuring, plotting and simulating |
| [results/](results/README.md) | Test data, charts and maps |
| [cad/](cad/) | Chassis dimensions and 3D-print files |
| [docs/](docs/) | Write-ups and setup guides |

## Tests

Every suite runs on GitHub on each push ([tests.yml](.github/workflows/tests.yml)). To run them yourself:

- **Firmware logic**, on a computer (needs `libgtest-dev`): `cmake -S firmware/tests -B firmware/tests/build && cmake --build firmware/tests/build && ctest --test-dir firmware/tests/build`
- **Python tools** (needs `python3-numpy`, `python3-matplotlib`, `python3-yaml` and `python3-pytest`): `python3 -m pytest tools/tests`
- **ROS packages:** `colcon test` from the workspace, as in [pi-setup.md](docs/pi-setup.md#2-the-robots-packages)

## Documents

- [build-plan.md](docs/build-plan.md): the final demo, milestones and design choices
- [parts-list.md](docs/parts-list.md): parts, prices, compatibility and wiring
- [bench-tests.md](docs/bench-tests.md): how each part was checked before assembly
- [pi-setup.md](docs/pi-setup.md): setting up and running the robot

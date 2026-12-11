# Build plan

The goal is a small two-wheel robot that maps a room by itself and drives to any point clicked on the map, with its software written layer by layer.

## Final demo

One unedited take, with no intervention beyond the final click:

1. Place the robot in a room it has never seen.
2. It explores on its own and builds the map.
3. It picks unexplored regions and chooses where to go next.
4. It avoids an obstacle placed in its path mid-run.
5. It finishes exploring and returns to its start.
6. A destination is clicked on the map, and it drives there.

Run it on a private network, such as a phone hotspot or travel router. ROS 2 has no login, so anyone on a shared network could drive the robot.

## Milestones

Each is a working capability and ends with a measurement.

| # | Milestone | Written | Reused | Done when |
| --- | --- | --- | --- | --- |
| [1](milestone-1.md) | Drive it | Motor firmware: wheel-speed control, command timeout, watchdog; the bridge to ROS | Pico SDK | Each wheel holds a commanded speed, with the PID step response plotted; the motors stop when commands stop |
| [2](milestone-2.md) | Know where it is | Wheel odometry; an EKF fusing the IMU | robot_localization, for comparison | Drift measured after driving a square; the EKF compared with robot_localization |
| [3](milestone-3.md) | See | Robot description (URDF) and transforms | LiDAR driver, SLAM Toolbox | A saved map of a room |
| [4](milestone-4.md) | Go places | A* with clearance from walls; a pure-pursuit path follower | Nav2, for comparison | Click a goal in RViz and it drives there; path length and time compared with Nav2 |
| [5](milestone-5.md) | Don't hit things | Local obstacle avoidance and a safety stop | Nav2's collision monitor, for comparison | Drives around a box dropped in its path; stops for a hand in front of the LiDAR |
| [6](milestone-6.md) | Explore | Frontier-based exploration | The stack from milestones 1–5 | The final demo runs start to finish |

**Stretch goals,** after milestone 6: an occupancy-grid mapper built from SLAM Toolbox's poses, and a speed limit that responds to WiFi faults.

## Hardware

The robot follows the [linorobot2](https://github.com/linorobot/linorobot2) reference design, which supplies a proven parts list and wiring, but with its own motor firmware. TurtleBot 3 and 4 were ruled out because their bases hide the motor control this project sets out to write.

| Part | Selection |
| --- | --- |
| Computer | Raspberry Pi 5 (4 GB) |
| Microcontroller | Raspberry Pi Pico 2 W |
| LiDAR | RPLIDAR C1 |
| IMU | MPU-6050 |
| Motors and driver | Two JGB37-520 12 V gear motors with encoders; Cytron MDD3A |
| Power | 3S 2200 mAh LiPo, 5 V 5 A converter, fuse, motor cutoff switch |

[parts-list.md](parts-list.md) has the prices, compatibility checks and wiring. The parts and tools cost about CAD $770 before tax.

## Computing setup

The laptop runs Ubuntu 24.04 and ROS 2 Jazzy under WSL2. Jazzy rather than the newer Lyrical Luth, because Nav2 and the drivers are more mature on it.

- **Graphics:** on a laptop with both Intel and NVIDIA GPUs, WSL falls back to slow software rendering without these in `~/.bashrc`. `glxinfo -B` should name D3D12 and NVIDIA.
  ```bash
  export GALLIUM_DRIVER=d3d12
  export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
  ```
- **Networking:** WSL2's default mode blocks ROS 2 from discovering the robot; [pi-setup.md](pi-setup.md#4-laptop-networking) has the fix.
- **Workspace:** `~/robot_ws`, in the Linux filesystem rather than under `/mnt/c`, with this repo in `src`. The Pi has its own copy.

## Safety

- A physical switch on the top deck cuts motor power.
- The firmware stops the motors when commands stop, and a hardware watchdog reboots a hung Pico with the motors stopped.
- A front bumper, wired to the Pico, stops the motors without the Pi. It catches what's above or below the LiDAR's plane.
- The battery is fused, and the firmware stops the motors and shuts the Pi down when it runs low.
- The robot is supervised whenever it drives: nothing on it detects a drop.

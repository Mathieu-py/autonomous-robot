# ROS 2 on the Pi

How the robot's Raspberry Pi 5 runs ROS 2 and the Pico bridge, and how the laptop talks to it. The Pi's first boot and power tests are in [bench-tests.md](bench-tests.md) (test 1).

Set up and checked on 10 November 2026: Ubuntu 24.04.5 on the Pi, ROS 2 Jazzy on both machines, and the laptop in WSL2.

## 1. ROS 2 Jazzy

Over SSH from Ubuntu (WSL) on the laptop, by the Pi's address on the home network: `ssh msevestre@10.0.0.224`. WSL can't resolve `robot-pi.local`. If the router gives the Pi a new address, its list of connected devices shows `robot-pi`'s. Then follow the [official install](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html):

```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt upgrade -y
sudo apt install -y ros-jazzy-ros-base ros-dev-tools
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
```

`ros-base` leaves out RViz and Gazebo, which run on the laptop.

**Gotcha: missing update sources.** The Pi's image listed only `noble` in `/etc/apt/sources.list.d/ubuntu.sources`, without `noble-updates`. The install then failed on `liblz4-dev` and `libzstd-dev`, whose versions must match libraries the security updates had already upgraded. Fixed with:

```bash
sudo sed -i 's/^Suites: noble$/Suites: noble noble-updates noble-backports/' /etc/apt/sources.list.d/ubuntu.sources
sudo apt update
```

These are still 24.04 packages. Don't run `do-release-upgrade`, which the login banner offers: Jazzy doesn't support 26.04.

**Check:** `ros2 doctor --report | grep "distribution name"` shows `jazzy`.

## 2. The robot's packages

Five ROS packages: `pico_bridge` (the Pico's serial link), `robot_description` (the URDF and `config/robot.yaml`, the one copy of the wheel diameter, track width, robot radius, ticks per rev and motor wiring), `wheel_odometry`, `robot_ekf` (our own EKF), and `robot_nav` (our own planner and follower, section 14).

```bash
mkdir -p ~/robot_ws/src && cd ~/robot_ws/src
git clone https://github.com/Mathieu-py/autonomous-robot.git
git clone https://github.com/Slamtec/sllidar_ros2.git  # the LiDAR driver, section 9
git -C sllidar_ros2 checkout 3430009  # the commit the robot runs
cd ~/robot_ws
sudo rosdep init; rosdep update
rosdep install --from-paths src --ignore-src -y
colcon build
colcon test-result --delete-yes && colcon test && colcon test-result --verbose | tail -1
echo "source ~/robot_ws/install/setup.bash" >> ~/.bashrc
```

The firmware folder is skipped; it's built on the laptop with the Pico SDK and flashed by copying `firmware/build/robot_firmware.uf2` onto the Pico in BOOTSEL mode. The C++ packages build optimised unless given another build type (`--cmake-args -DCMAKE_BUILD_TYPE=Debug`, say): the Pi runs them several times slower without it.

To update later, run `sudo apt update && sudo apt upgrade` (ROS and its network code come from ROS's own apt source, which Ubuntu's automatic updates skip), then `git pull` in `~/robot_ws/src/autonomous-robot`, then the `rosdep install`, `colcon build` and `colcon test` lines again from `~/robot_ws`, and restart the bridge (`sudo systemctl restart pico-bridge`), and the robot's nodes if section 11's service runs them (`sudo systemctl restart robot-launch`). Upgrade with time left to re-run the checks in sections 8 and 10, not on a demo day. If the pull changed `firmware/`, also build and test it on the laptop and reflash the Pico (section 7): the firmware and the bridge must speak the same line format.

**Check:** 0 failures.

## 3. The Pico's USB link

The Pico plugs into one of the Pi's USB-A ports. The Pi's USB-C port is power only.

```bash
sudo usermod -aG dialout $USER                # serial port access; log in again after
sudo systemctl disable --now ModemManager     # it probes new serial devices with modem commands
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="2e8a", ATTRS{idProduct}=="0009", SYMLINK+="pico", GROUP="dialout", MODE="0660"' | sudo tee /etc/udev/rules.d/99-pico.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

The udev rule names the Pico `/dev/pico` whatever `ttyACM` number it gets: on a replug it came up as `ttyACM1`. `2e8a:0009` is the Pico SDK's USB serial on the RP2350. `/dev/pico` is the bridge's default port.

Run the bridge (once section 6 is done, it starts at boot instead). It needs `robot.yaml` and won't start without it:

```bash
ros2 run pico_bridge pico_bridge_node --ros-args --params-file ~/robot_ws/install/robot_description/share/robot_description/config/robot.yaml
```

**Check:** it logs `Connected to the Pico on /dev/pico`, then `Pico FIRMWARE: protocol 1, build <commit>`, the firmware it's talking to; `ros2 topic hz /joint_states` shows 50 Hz; `/battery` reads the supply. Keep the robot still for its first second: the bridge measures the gyro's offset (it logs `Gyro offset`) before `/imu/data_raw` starts, also at 50 Hz. `/pico/stop_reason` holds the Pico's latest stop reason, `none` while the motors may run. Measured: 50.00 Hz with 0.02 ms jitter on the Pi, 11.93 V on a 12 V supply, and turning the first wheel by hand moved the left joint.

A low-battery stop when the bridge starts is expected if the motor supply is off: the Pico reads the battery through the divider, so it reads about 0 V until the supply comes on, and the stop clears once it's above 11.0 V.

## 4. Laptop networking

WSL2's default NAT mode hides it behind a virtual adapter, so ROS discovery can't reach the Pi. In Windows:

1. Put this in `%USERPROFILE%\.wslconfig`:
   ```
   [wsl2]
   networkingMode=mirrored
   ```
2. In PowerShell as Administrator, let ROS 2 traffic for domain 17 into WSL, and nothing else ([Microsoft's WSL networking docs](https://learn.microsoft.com/en-us/windows/wsl/networking)). Domain 17's ports are 11650 to 11899 (7400 + 250 × 17 onwards):
   ```
   Set-NetFirewallHyperVVMSetting -Name '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -DefaultInboundAction Block
   New-NetFirewallHyperVRule -Name ROS2-Domain17 -DisplayName 'ROS 2, domain 17' -Direction Inbound -VMCreatorId '{40E0AC32-46A5-438A-A0B2-2B479E8F2E90}' -Protocol UDP -LocalPorts 11650-11899
   ```
3. Run `wsl --shutdown` (this also restarts Docker Desktop). WSL then has an address on the home network (`10.0.0.55`, with the Pi at `10.0.0.224`; the router can change both).

On both machines, the same ROS domain keeps the robot's topics apart from any other ROS on the network:

```bash
echo "export ROS_DOMAIN_ID=17" >> ~/.bashrc
```

A node started before this keeps the old domain, so restart the bridge in a terminal where `echo $ROS_DOMAIN_ID` prints 17. ROS commands on the laptop run in Ubuntu (WSL), not PowerShell.

The domain only keeps ROS systems apart and secures nothing: ROS 2 has no login, so anyone on the same WiFi can see and drive the robot. Use home WiFi or your own hotspot, never a shared or campus network.

**Check:** a `ros2 topic pub` on either machine reaches a `ros2 topic echo /chatter std_msgs/msg/String` on the other; the laptop sees `/joint_states` at 50 Hz. Measured: 50.0 Hz, with a few milliseconds of WiFi jitter.

## 5. Driving from the laptop

With the bridge running on the Pi:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

**Checked 10 November 2026** with the wheels lifted on the 12 V bench supply: both wheels followed every key, and stopping the bridge mid-drive stopped them through the Pico's 250 ms command timeout.

## 6. Low-battery power-off and starting at boot

At 10.2 V (3.4 V per cell) the Pico repeats `SHUTDOWN: battery critically low` until the bridge powers the Pi off. Otherwise the converter keeps the Pi running down to about 8 V, which damages the LiPo. The Pico doesn't ask when it reads no battery at all, so the Pi can still run on its own supply.

Let the bridge power off the Pi, and nothing else, without a password:

```bash
echo 'msevestre ALL=(root) NOPASSWD: /usr/bin/systemctl poweroff' | sudo tee /etc/sudoers.d/robot-poweroff
sudo chmod 440 /etc/sudoers.d/robot-poweroff
sudo visudo -c
```

After a power-off the Pi still draws about 1.3 W, so unplug the battery.

**Never run `sudo rpi-eeprom-config --edit` on this Pi.** Ubuntu's tool rewrites the bootloader with the older image it ships (December 2025), and on 23 November that left this board unable to start its memory: 8 short blinks, repeating. The fix was Raspberry Pi's `rpi-boot-eeprom-recovery-<date>-2712-sd.zip` from the [rpi-eeprom releases](https://github.com/raspberrypi/rpi-eeprom/releases): copy `recovery.bin`, `pieeprom.bin` and `pieeprom.sig` from its image onto the card's boot partition, power on until the LED blinks fast, then take the three files off again. `sudo rpi-eeprom-update` with no options only ever installs a newer bootloader, so it's safe.

Start the bridge at boot, and again if it exits, as it does when the Pico is replugged or reboots. It waits up to 30 s for WiFi first: ROS only uses the networks that are up when a node starts. The service passes it `robot.yaml`. Copy the service file again whenever it changes in the repo.

```bash
sudo cp ~/robot_ws/src/autonomous-robot/ros/pico_bridge/systemd/pico-bridge.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now pico-bridge
journalctl -u pico-bridge -f          # its log
```

To run the bridge by hand instead, `sudo systemctl stop pico-bridge` first: only one bridge can open the Pico's port.

**Check:**

1. `sudo -n /usr/bin/systemctl poweroff` powers the Pi off without asking for a password.
2. After a reboot, the laptop sees `/joint_states` at 50 Hz without anything started on the Pi. A Pi that has powered off shows a steady red LED: press its power button, or unplug the battery until the LED goes out.
3. End to end: with the battery unplugged, feed the XT60 from the bench supply and turn it down to 10.0 V. Within a few seconds the Pi powers off, and the log's last line reads `Pico: SHUTDOWN: battery critically low. Powering off the Pi`.

## 7. Reflashing the Pico from the Pi

The Pico's BOOTSEL button is under the upper deck, but the firmware reboots into BOOTSEL when its serial port is set to 1200 baud. Build on the laptop with pico-sdk 2.3.1 (CMake stops on anything older), then copy the firmware over from the repo folder in WSL:

```bash
export PICO_SDK_PATH=~/pico/pico-sdk
cmake -S firmware -B firmware/build && cmake --build firmware/build -j
scp firmware/build/robot_firmware.uf2 msevestre@10.0.0.224:~
```

Flash only drive builds (`kMode = Mode::kDrive`) this way. A bench build starts its test once a serial viewer connects, and the bridge's open port counts as one. The test stops for good on any serial input, so the bridge's first command stops it, but run bench tests with the bridge off (`sudo systemctl disable --now pico-bridge`), the wheels lifted, and a serial viewer, where any key stops the test. PuTTY and `screen` send nothing on connect; minicom's modem init string would stop the test at once.

On the Pi:

```bash
sudo systemctl stop pico-bridge
stty -F /dev/pico 1200                # the Pico reboots as a USB drive named RP2350
sleep 3
sudo mount -L RP2350 /mnt
sudo cp ~/robot_firmware.uf2 /mnt && sync
sudo umount -l /mnt                   # the Pico has already rebooted into the new firmware
sudo systemctl start pico-bridge
```

The bridge's log (`journalctl -u pico-bridge -n 5 --no-pager`) then shows the new build in `Pico FIRMWARE: protocol 1, build <commit>`; `-dirty` means it was built with uncommitted changes somewhere in the repo. If the firmware and the bridge speak different protocol versions, the bridge logs `The Pico's firmware speaks protocol ...: not driving` and sends no commands, so the wheels stay still, until whichever is older is updated. It still powers the Pi off on a flat battery.

## 8. Frames, wheel odometry and the EKF

| Node | Publishes | From |
| --- | --- | --- |
| `robot_state_publisher` | The robot's frames: `base_link` on the floor under the axle, the wheels, the caster, `imu_link` and `laser` | The URDF |
| `wheel_odometry` | `/odom` | `/joint_states` |
| `robot_ekf`, our EKF | `/ekf/odom`, `/ekf/gyro_bias` and the `odom → base_link` transform | `/odom`'s speed and turn rate, and the gyro's turn rate |
| `ekf_filter_node`, robot_localization's EKF | `/odometry/filtered` | The same, for comparison |

Only our EKF publishes `odom → base_link`, the robot's pose for everything else, as it was the more accurate in the square tests ([milestone 2](milestone-2.md)). What to know about it:

- **Slipping:** while the wheels slip it turns by the gyro alone, and logs `Wheels slipping`.
- **Standing still:** until it has learned the gyro's offset, a standing robot's heading creeps, by up to 0.6° in a 2.4 s stop. Localization corrects that at its next match.
- **Restarts:** if both sensors stop for over a second, usually because the bridge restarted, it keeps the pose and learns the rest afresh.

With the bridge running, in its own terminal on the Pi:

```bash
ros2 launch robot_description robot.launch.py
```

It logs `Wheel diameter 0.0670 m, separation 0.1704 m`, and `ros2 topic hz /odometry/filtered` and `ros2 topic hz /ekf/odom` each show about 50 Hz. On the laptop, `rviz2` with Fixed Frame `odom`, a **TF** display and a **RobotModel** display reading `/robot_description` shows the robot moving as it drives. Read the pose with `ros2 run tf2_ros tf2_echo odom base_link`.

**Check:** with the robot on the floor, run `python3 tools/odom_drive.py straight 1.0` or `spin 720` on the Pi, from `~/robot_ws/src/autonomous-robot`. (From the laptop the pose arrives late over WiFi, so the robot stops late.) It drives that far by the robot's pose, stops, and prints where the robot ended by that pose and by `/odom` alone. Compare `/odom`'s line with a tape measure to check the wheel calibration: after the floor calibration, 1 m read 0.2% long and two full turns were within 0.2% ([results](../results/README.md#odometry-calibration-odometry)).

**Replaying a recording** through the same nodes, on the laptop, needs a recording with `/joint_states` and `/imu/data_raw`. Use a domain of its own in every terminal involved, RViz included, so the replay never mixes with a robot that's switched on. In one terminal:

```bash
export ROS_DOMAIN_ID=18
ros2 launch robot_description robot.launch.py use_sim_time:=true lidar:=false
```

and in another:

```bash
export ROS_DOMAIN_ID=18
ros2 bag play <bag dir> --clock --topics /joint_states /imu/data_raw
```

`wheel_odometry` recomputes `/odom` from the wheels, so the recording's own `/odom` is left out. Each gyro message keeps the covariance it was recorded with, and the EKFs weigh the gyro by that. Relaunch before replaying the same recording again: robot_localization ignores readings older than the last it received, so `/odometry/filtered` would freeze. (Our EKF restarts by itself when time goes back, logging `Time went back`, and `wheel_odometry` carries on from where the last replay ended.)

**Replaying through our EKF alone**, to try a change to it on drives already made, needs a recording with `/odom` and `/imu/data_raw`: the square tests' and the tours' from 8 December 2026 on. On the laptop, after `colcon build`, it takes a second or so:

```bash
ros2 run robot_ekf ekf_replay <bag dir> > poses.csv
```

It runs each reading through the EKF in time order, as the node does, and writes the pose at each wheel reading. As it starts afresh, it differs slightly from the robot's own `/ekf/odom`: at most 0.8 cm and 0.12° over a 17 m tour on 8 December. `python3 tools/end_pose_errors.py <bag dir> <floor csv> poses.csv` scores it on a square test ([results](../results/README.md#square-tests-squares)), and `python3 tools/standing_drift.py <bag dir> poses.csv` shows how far it moved while the robot stood at each goal of a tour, against how far the scans say the robot really moved.

## 9. The LiDAR

The RPLIDAR C1 plugs into one of the Pi's USB ports through its adapter board, and Slamtec's `sllidar_ros2` driver publishes its scans. `robot.launch.py` starts it with the rest; `lidar:=false` leaves it out. Its 800 mA start-up draw needs `usb_max_current_enable=1` from [bench test 1](bench-tests.md#1-pi-power).

**Scan times.** The driver stamps each scan about 80 ms before it's taken, which would put it where the robot had been 80 ms before. So `robot.launch.py` sends the driver's output to `/scan_raw`, and [scan_restamp.py](../ros/robot_description/scripts/scan_restamp.py) republishes it on `/scan` stamped 80 ms later (`offset_s`). [scan_lag.py](../tools/scan_lag.py) measures what's left, on a recording with turns in it; it should read about 0 ([milestone 5](milestone-5.md#changed-after-the-milestone)). On the laptop, ROS 2 sourced:

```bash
python3 tools/scan_lag.py ~/bags/<recording>
```

Name it `/dev/lidar`, as the Pico is `/dev/pico`. `10c4:ea60` is the adapter's CP2102N USB serial chip:

```bash
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="lidar", GROUP="dialout", MODE="0660"' | sudo tee /etc/udev/rules.d/99-lidar.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo udevadm settle; ls -l /dev/lidar
```

The driver isn't in Jazzy's packages, so section 2 clones it next to this repo, at a fixed commit, and builds it with the rest.

The URDF's `laser` frame is on the laser plane, 151.8 mm up, at the LiDAR's centre from [cad/layout.py](../cad/layout.py) (45 mm behind the axle, 10 mm right of centre), turned 180°: the driver's x points at the LiDAR's cable, which faces the rear.

**Check, 27 November 2026:** on its own (`ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/lidar`) it logs health OK and `Standard, sample rate: 5 Khz, max_distance: 16.0 m, scan frequency:10.0 Hz`; `ros2 topic hz /scan` shows 10.02 Hz with 1.2 ms of jitter, and `vcgencmd get_throttled` stays at `0x0` on the battery. In RViz with Fixed Frame `laser`, a box 30 cm in front of the robot showed on the laser's −x axis, and one 30 cm to its left on −y, hence the 180° turn. Then with `robot.launch.py` and Fixed Frame `odom`, a 180° turn on the spot (`odom_drive.py spin 180`) left the walls within 1 mm (median) of where they were, measured on screenshots before and after, and they stayed put while it turned.

## 10. Mapping with SLAM Toolbox

SLAM Toolbox builds the map from `/scan` and the EKF's `odom → base_link`, and publishes `/map` and the `map → odom` transform. `config/slam.yaml` is its default online, asynchronous config with a few changes: `base_frame: base_link`, the C1's 12 m range, `use_map_saver: false`, and, for exploring (section 15), a scan added every 20–30 cm of travel rather than about every metre, the map published every second rather than every 5, and sharper matching, as localization's (section 12). `use_map_saver: false` removes SLAM Toolbox's `save_map` service, which passes the requested file name to a shell, so anyone on the network could run commands on the Pi; maps are saved with `map_saver_cli` instead (below). The `rosdep install` line in section 2 installs it. With `robot.launch.py` running, in another terminal on the Pi:

```bash
ros2 launch robot_description slam.launch.py
```

It logs `Activating`, then registers the LiDAR when the first scan arrives. (SLAM Toolbox's launch configures it, then activates it once configured; if the reply to the first is lost, it logs `Configuring` but never `Activating`, and `ros2 lifecycle set /slam_toolbox activate` starts it.) `ros2 param get /slam_toolbox max_laser_range` then reads 12.0. On the laptop, RViz with Fixed Frame `map` and a **Map** display on `/map` shows the map grow as the robot drives. Drive with teleop at 0.1 m/s and 0.5 rad/s (`ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.1 -p turn:=0.5`), and come back to the start so it can close the loop. Save the map from the laptop:

```bash
mkdir -p ~/maps && ros2 run nav2_map_server map_saver_cli -f ~/maps/<name>
```

It writes `<name>.pgm`, the image, and `<name>.yaml`, its scale (5 cm per pixel) and origin.

**To localize on the map later** (section 12), start the mapping on a taped start mark, right after restarting the robot's nodes there (`sudo systemctl restart robot-launch`), so our EKF, and with it the map's origin, start on that mark. Before stopping SLAM, save its pose graph too, on the Pi:

```bash
mkdir -p ~/maps
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/home/msevestre/maps/room'}"
```

It writes `room.posegraph` and `room.data`, which localization loads; the image alone isn't enough.

**Check, 27 November 2026:** the first map matched a tape measure to within 4 cm over five distances from 0.15 to 2.9 m ([results](../results/README.md#maps-maps)).

## 11. The robot's nodes at boot (optional)

For runs without an SSH terminal, such as the demo, `robot.launch.py` can start at boot, as the bridge does. Each node already restarts 2 s after it dies; the service also restarts the launch itself.

```bash
sudo cp ~/robot_ws/src/autonomous-robot/ros/robot_description/systemd/robot-launch.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now robot-launch
```

While it runs, don't also start `robot.launch.py` by hand: two copies would publish every transform twice. Stop it first with `sudo systemctl stop robot-launch`, and `sudo systemctl disable robot-launch` keeps it off after a reboot. Its log: `journalctl -u robot-launch -f`. Copy the file again, then `sudo systemctl daemon-reload`, whenever it changes. A respawned `robot_ekf` starts again at the origin, so `odom` jumps; SLAM Toolbox's `map → odom` takes that up.

**Check:** `systemctl status robot-launch` shows `active (running)`, and `ros2 topic hz /ekf/odom` shows about 50 Hz with no launch terminal open.

## 12. Localizing on a saved map

SLAM Toolbox's localization mode places the robot on a saved map without changing it: it publishes `map → odom` from the saved pose graph and the live scans. `config/localization.yaml` is its default config with our frame, the C1's range, and a start pose at the map's origin, the mark where mapping started (section 10). It also matches a scan every 0.5 s, standing still too, and more sharply than the default ([milestone 5](milestone-5.md#changed-after-the-milestone) has why).

- Its `/map` also shows what its latest scans see, so the planners plan round a fixed obstacle that isn't on the saved map once it's in view.
- Every 2–3 s it logs `num_threads: 50 exceeds maximum available ... 4`, which is harmless.
- Don't run it alongside `slam.launch.py`: both publish `map → odom`.

With the robot on the start mark and its nodes running (section 11), on the Pi:

```bash
ros2 launch robot_description localization.launch.py
```

`map:=<path>` loads a pose graph other than `~/maps/room` (given without its extension). It logs `Activating`. On the laptop, RViz with Fixed Frame `map`, a **Map** display on `/map` and a **LaserScan** display on `/scan` shows the scan on the map's walls. Started anywhere else, set the pose with RViz's **2D Pose Estimate** (click where the robot is and drag the way it faces), and the scan snaps onto the walls.

**Check:** drive a loop with teleop and come back to the mark. The scan stays on the walls, and `ros2 run tf2_ros tf2_echo map base_link` reads within a few cm and about 1° of where it started, while `odom → base_link` alone drifts. Measured on 29 November 2026, on the room mapped that day: back on ticks at the deck's front and rear edges after a loop, the map pose read 3 mm and 0.4° from where it started, and that includes how closely the robot was parked back. Started 44 cm ahead of the mark and turned slightly right, with its pose set by 2D Pose Estimate, it read 43 cm ahead and 6° right.

## 13. Driving to goals with Nav2

Nav2 is the yardstick for our own stack: both drive the same goals and are compared ([milestone 4](milestone-4.md), [milestone 5](milestone-5.md)). `config/nav2.yaml` is its default config cut down to the servers `nav2.launch.py` starts, with the lines changed marked `ours`:

- A* (NavFn) through the map's free space only, and Regulated Pure Pursuit at 0.2 m/s
- Costmaps from `/scan` around the bumper's 12.7 cm radius. `robot_radius` must equal `ROBOT_RADIUS_M` in `robot_nav.launch.py`.
- A goal tolerance of 5 cm and 14°
- A velocity smoother inside `robot.yaml`'s wheel limits, then the collision monitor (`cmd_vel_smoothed` in, `/cmd_vel` out), which slows the robot to stay at least 1 s from touching anything the LiDAR sees

With localization running (section 12) and teleop closed (both publish `/cmd_vel`), in another terminal on the Pi:

```bash
ros2 launch robot_description nav2.launch.py
```

It logs `Managed nodes are active`. In RViz on the laptop (section 12's displays), click **2D Goal Pose** where the robot should go and drag the way it should face: it plans, drives there and turns to that heading. A **Path** display on `/plan` shows the plan. It sees only what the LiDAR sees, 15 cm up, so lower things and drops aren't on its costmaps. The bumper stops it when it touches something low, but nothing stops it at a drop: stay beside it. To stop it, send a goal where it stands, or Ctrl+C the launch; the bridge zeroes the wheels 1 s after the last `/cmd_vel`.

To drive a list of goals one after another and log each run, on the Pi:

```bash
cd ~/robot_ws/src/autonomous-robot
python3 tools/goal_runs.py results/nav/goals-room.csv ~/<YYYY-MM-DD>-runNN-nav2.csv
```

It writes to the Pi's home folder, not into the repo: a results file there would block the next `git pull` once the same file comes in from the laptop's commit. Copy it into the repo on the laptop:

```bash
scp msevestre@10.0.0.224:~/<YYYY-MM-DD>-runNN-nav2.csv ~/robot_ws/src/autonomous-robot/results/nav/
```

The goals CSV gives each goal's `x_m`, `y_m` and `yaw_deg` in the `map` frame; [goals-room.png](../results/nav/goals-room.png) shows the room's five, which end back on the start mark. A goal counts as reached once the robot stands still, neither moving nor turning, within 10 cm of it, and fails after 90 s, when it's stopped with a goal where the robot stands. Each row logs whether it was reached, the time, the path driven and the straight line, and how far from the goal's position and heading the robot stopped. Ctrl+C sends a goal where the robot stands, which stops it.

**Check:** started on the mark, all five goals are reached, each within 5 cm and 14.3° (0.25 rad), and the robot ends back on the mark ([results](../results/README.md#navigation-nav)).

**Without the robot,** on the laptop, `sim.launch.py` runs Nav2's loopback simulator on the saved map. It drives by `/cmd_vel`, sees the map's walls, and starts on the start mark, so `nav2.launch.py`, `robot_nav.launch.py` and `goal_runs.py` run on it as on the robot. Install `ros-jazzy-nav2-loopback-sim` and `ros-jazzy-nav2-map-server` once. Keep it off the robot's network: in each terminal, `export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, then `ros2 launch robot_description sim.launch.py` (`map:=<path>` for a map other than `~/maps/room`), and a navigation stack and RViz or `goal_runs.py` in others. One `Transform lookup failed` error at its start is the simulator looking before the robot's frames are up.

To put a box in the robot's way that isn't on the planners' map:

- **From the start:** `python3 tools/add_box.py ~/maps/room ~/maps/room-box 0.85 -0.15 0.3` copies the map with a 30 cm box centred at (0.85, −0.15), and `sim_map:=$HOME/maps/room-box` on `sim.launch.py` gives it to the simulator's LiDAR. RViz shows it on `/sim_map`.
- **While it drives:** RViz's **Publish Point** drops a 30 cm box where it's clicked.

The LiDAR is [simulated_lidar.py](../tools/simulated_lidar.py), as the simulator's own reads up to 5 cm long near corners. `noise_m:=0.01` adds a normal error of 1 cm to each range.

## 14. Driving to goals with our own planner and follower

Our own stack (milestones 4 and 5) is in `robot_nav`, started by `robot_nav.launch.py`:

- **Planner** ([cost_grid.hpp](../ros/robot_nav/include/robot_nav/cost_grid.hpp), [a_star.hpp](../ros/robot_nav/include/robot_nav/a_star.hpp)): plans with A* from the robot to each `/goal_pose`, and publishes the path on `/plan`. It keeps 15.7 cm from the centres of wall and unmapped cells, and prefers open space. On each new map it plans again, and sends the new path if the old one is shut or the new one is clearly shorter.
- **Follower** ([path_follower.hpp](../ros/robot_nav/include/robot_nav/path_follower.hpp)): drives the path by pure pursuit, at up to 0.4 m/s where there's room, to within 1 cm and 1° of the goal. It then waits 1 s, creeps up to the goal if it's still 1–5 cm off ([goal_settler.hpp](../ros/robot_nav/include/robot_nav/goal_settler.hpp)), and logs `At the goal` with how far off it ended. It publishes each goal reached on `goal_reached` and each dropped on `goal_dropped`. It waits while the robot's pose or the scan is over 0.5 s old, and goes quiet when done, so teleop can drive.
- **Avoidance** ([local_planner.hpp](../ros/robot_nav/include/robot_nav/local_planner.hpp)): steers round what the LiDAR sees that isn't on the map. After 10 s without getting further along the path it drops it, with `Blocked: no further along the path`.
- **Bumper** ([bumper_recovery.hpp](../ros/robot_nav/include/robot_nav/bumper_recovery.hpp)): after a hit, the Pico stops the motors and the follower backs up 20 cm, clears the stop and carries on. The planner keeps the hit as a wall until it restarts. If the bumper stays pressed, or the Pico stops for another reason, the path is dropped.
- **Safety stop** ([safety_stop.hpp](../ros/robot_nav/include/robot_nav/safety_stop.hpp)): relays the follower's `cmd_vel_nav` to `/cmd_vel`, but sends zero if the robot couldn't stop 1 cm short of what the LiDAR sees, if the scan is over 0.5 s old, or if the follower falls silent while moving.

How each works, and why, is in [milestone 4](milestone-4.md), [5](milestone-5.md) and [6](milestone-6.md).

Don't run it alongside `nav2.launch.py`: both answer `/goal_pose` and drive. With localization running (section 12), on the Pi:

```bash
ros2 launch robot_description robot_nav.launch.py
```

Send goals from RViz's **2D Goal Pose** or with `goal_runs.py`, as in section 13, into `~/<YYYY-MM-DD>-runNN-ours.csv` on the Pi. A goal within 15.7 cm of a wall or of unmapped space is refused with a warning, and the robot stops: any nearer and the follower couldn't keep its margin there.

To try a guard by hand, drive teleop through it rather than straight to the wheels, at 0.2 m/s, with no goal running: with `robot_nav.launch.py` running, on the Pi,

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -r cmd_vel:=cmd_vel_nav
```

and for Nav2's collision monitor, with `nav2.launch.py` running instead, `-r cmd_vel:=cmd_vel_smoothed`. Hold `i` to drive at a wall, or at a hand in front of the LiDAR: the robot stops short. Teleop repeats its command only while a key is held, so let go to stop: our safety stop zeroes the wheels 0.2 s after the last one. Turning on the spot always passes.

**Check:** started on the mark, all five room goals are reached, each within about 1 cm and 1°, and the robot ends within a few centimetres of the mark ([results](../results/README.md#navigation-nav)).

## 15. Exploring a room

With `explore:=true`, `robot_nav.launch.py` explores on its own (milestone 6): SLAM Toolbox maps from nothing (section 10), and our planner chooses where to go.

- **Frontiers** ([frontiers.hpp](../ros/robot_nav/include/robot_nav/frontiers.hpp)): the edges of what's mapped, found on each map. Each one's goal is the cell nearby that's cheapest to reach and that the robot could drive on into it from.
- **The explorer** ([explorer.hpp](../ros/robot_nav/include/robot_nav/explorer.hpp)), in the planner: drives to the cheapest frontier until none is left, or 15 minutes have passed (`explore_time_s`), and logs `No frontier left` or `Out of time`. It then goes back to where it started, and logs `Explored, and back at the start`. It leaves frontiers more than 8 m from the start (`explore_max_distance_m`). A goal sent from RViz ends exploring.
- **Ledges:** the LiDAR sees the floor past a ledge below its plane, so the map shows it open, and only the bumper finds the ledge. Each hit stays a wall for the planner (section 14's bumper), so once a hit or two shut a ledge, the frontiers past it go grey and are left. A board or boxes across it, tall enough for the LiDAR, keeps the robot off it altogether.
- **In RViz,** a **MarkerArray** display on `/frontiers` shows frontier cells blue (grey where the robot can't get near), their goals as blue dots, and the current goal as an orange arrow.

On the start mark, with the room's door shut, restart the robot's nodes there (`sudo systemctl restart robot-launch`), so the map starts on the mark. Then, each in its own terminal on the Pi:

```bash
ros2 launch robot_description slam.launch.py
```

```bash
ros2 bag record -o ~/bags/<YYYY-MM-DD>-explore-NN /scan /scan_raw /tf /tf_static /odom /ekf/odom /imu/data_raw /plan /goal_pose /goal_reached /goal_dropped /bumper_hits /map /frontiers /cmd_vel /cmd_vel_nav /pico/stop_reason /rosout
```

```bash
ros2 launch robot_description robot_nav.launch.py explore:=true
```

It starts on the first map. Once it's back, click a destination with RViz's **2D Goal Pose**, then save the map from the laptop and compare it with the room's saved map:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/maps/<YYYY-MM-DD>-explore-NN
python3 tools/compare_maps.py ~/maps/<YYYY-MM-DD>-explore-NN ~/maps/room
```

`compare_maps.py` fits the explored map onto the other by its walls, then gives the share of the other's floor it knows, and how far its walls lie from the other's.

**In the simulator,** make the world closed first: a saved map is open to unmapped space wherever the LiDAR saw past something, and the simulated robot would drive out into nothing. `python3 tools/solid_world.py ~/maps/room ~/maps/room-solid` makes unmapped space wall but for specks. Then `sim.launch.py explore:=true sim_map:=$HOME/maps/room-solid`, which starts SLAM Toolbox in place of the simulator's `map → odom`, and `robot_nav.launch.py explore:=true`.

To try a change out, [sim_explore.py](../tools/sim_explore.py) does all that, start to finish, for several worlds at once, and prints a row for each: how long it explored and took to get back, its path, top speed and goals, how much of its way it had already been, the share of the floor it can reach that it mapped, how near the walls its centre came, and how far from its start it ended. On the laptop, with the workspace built and sourced:

```bash
python3 tools/hollow_world.py results/exploration/2026-12-09-run04-second-room ~/maps/room2-hollow
python3 tools/sim_explore.py ~/maps/room-solid ~/maps/room2-hollow
```

`hollow_world.py` makes a world as `solid_world.py` does, but with hollow furniture and gaps in its walls, as a LiDAR sees a real room. Each run's logs and bag go in `~/sim/`, and it takes about 2 minutes, on ROS domains of its own (60 up), off the robot's network.

**Check:** started on the mark with no map, it explores, comes back to the mark, and the map covers the room. The last four runs took 75–156 s and ended within 2 cm of the mark ([results](../results/README.md#exploring-exploration)).

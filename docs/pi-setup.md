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

Five ROS packages: `pico_bridge` (the Pico's serial link), `robot_description` (the URDF and `config/robot.yaml`, the one copy of the wheel diameter, track width, ticks per rev and motor wiring), `wheel_odometry`, `robot_ekf` (our own EKF), and `robot_nav` (our own planner and follower, section 14).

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
   Until 27 November this step was `-DefaultInboundAction Allow`, which opened every service in WSL to every network the laptop joined.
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

`robot_state_publisher` publishes the URDF's frames (`base_link` on the floor under the axle, the wheels, the caster and `imu_link`), and `wheel_odometry` turns `/joint_states` into `/odom`. Two EKFs combine `/odom`'s speed and turn rate with the gyro's turn rate, side by side for comparison: robot_localization's (`config/robot_localization.yaml`) into `/odometry/filtered`, and ours (`robot_ekf`) into `/ekf/odom`. Ours also estimates the gyro's zero offset, published on `/ekf/gyro_bias`, and turns by the gyro alone while the wheels slip; it logs `Wheels slipping` when that happens. As it learns the offset, each reading corrects the heading it held before, but never the position, which only adds up the speed: localization has already corrected the position's past through `map → odom` (section 12), and correcting it here too moved the pose of a robot standing at a goal by up to 8.3 cm in 11 s on 7 December 2026, while its scans showed it still (changed on 8 December; [milestone 2](milestone-2.md#changed-after-the-milestone)). Until it has learned the offset, a standing robot's heading still creeps, by up to 0.6° in a 2.4 s stop at a goal, and localization takes that up at its next match. If both sensors stop for over a second, usually the bridge restarting, it keeps the pose but learns the speed, turn rate and gyro offset afresh, since the bridge re-measures the offset when it starts. It sorts the two sensors' readings by time first, releasing each once both sensors have caught up, so `/ekf/odom` runs only a few milliseconds behind `/odom` (about 40 ms until 28 November, when each reading waited 30 ms past the newest). Ours was the more accurate in the square tests, so it also publishes the `odom → base_link` transform: the robot's pose for RViz, `tools/odom_drive.py` and, later, Nav2. `wheel_odometry` doesn't publish one, and `config/robot_localization.yaml` turns robot_localization's off. The `rosdep install` line in section 2 installs robot_localization and Eigen. With the bridge running, in its own terminal on the Pi:

```bash
ros2 launch robot_description robot.launch.py
```

It logs `Wheel diameter 0.0670 m, separation 0.1704 m`, and `ros2 topic hz /odometry/filtered` and `ros2 topic hz /ekf/odom` each show about 50 Hz. On the laptop, `rviz2` with Fixed Frame `odom`, a **TF** display and a **RobotModel** display reading `/robot_description` shows the robot moving as it drives. Read the pose with `ros2 run tf2_ros tf2_echo odom base_link`.

**Check:** with the robot on the floor, run `python3 tools/odom_drive.py straight 1.0` or `spin 720` on the Pi, in another SSH terminal from `~/robot_ws/src/autonomous-robot`. Over WiFi from the laptop the pose arrives late, so the robot stops later and less consistently, and `odom_drive.py` stops early if no new pose arrives for 0.3 s. It drives that far by the robot's pose (`odom → base_link`), stops, and prints where the robot ended by that pose and by `/odom` alone: compare `/odom`'s line with a tape measure to check the wheel calibration. Each move aims short by how far the robot carries on after deciding to stop (11 mm, 2.0°), so it stops close to the target. After the floor calibration on 25 November 2026, 1 m read 0.2% long and two full turns within 0.2% either way ([results](../results/README.md#odometry-calibration-odometry)).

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

**Scan times.** The driver stamps a scan when it starts waiting for the sweep, so each was taken about 80 ms after its stamp: 75–85 ms on 32 turns over four tours on 7–8 December 2026. SLAM Toolbox takes a whole scan as seen at its stamp, so while the robot moved it placed it where it had been 80 ms before. `robot.launch.py` therefore remaps the driver's output to `scan_raw`, and [scan_restamp.py](../tools/scan_restamp.py) republishes it on `/scan` stamped 80 ms later (`offset_s`), about mid-sweep; the follower and the safety stop count a scan's age from half a sweep before its stamp. [scan_lag.py](../tools/scan_lag.py) measures the offset on a recording with turns in it: it fits each scan onto the next through each turn and finds the offset that best lines the scans' headings up with the EKF's. On 9 December's three tours it read −5 to +5 ms (medians), against +80 ms before. On the laptop, ROS 2 sourced:

```bash
python3 tools/scan_lag.py ~/bags/<recording>
```

Name it `/dev/lidar`, as the Pico is `/dev/pico`. `10c4:ea60` is the adapter's CP2102N USB serial chip:

```bash
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="lidar", GROUP="dialout", MODE="0660"' | sudo tee /etc/udev/rules.d/99-lidar.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
sudo udevadm settle; ls -l /dev/lidar
```

The driver isn't in Jazzy's packages, so section 2 clones it next to this repo, at a fixed commit, and builds it with the rest, as in the [bench test](bench-tests.md#2-lidar). On a Pi set up before 27 November, run section 2's two driver lines in `~/robot_ws/src`, then `colcon build --packages-select sllidar_ros2` from `~/robot_ws`. On a Pi that already has the driver, pin it with `git -C ~/robot_ws/src/sllidar_ros2 checkout 3430009`.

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

SLAM Toolbox's localization mode places the robot on a saved map without changing it: it publishes `map → odom` from the saved pose graph and the live scans, for driving to goals on a map that stays the same from run to run. `config/localization.yaml` is SLAM Toolbox's default localization config with our frame, the C1's range, `use_map_saver: false`, and a start pose at the map's origin, the mark where mapping started (section 10). It also matches a scan every 0.5 s (`minimum_time_interval`), standing still too, rather than every 50 cm or 29° of travel, and matches it more sharply (`correlation_search_space_smear_deviation` 0.03, from 0.1). Matching only as it travelled, its pose at a goal rested on the last scan it had matched driving in: replaying 8 December 2026's tours through it offline, matching while still moved the end pose 2.0–2.4 cm forward, so that run 01 ended 3.7 cm ahead of its start, against 3.2 cm by hand, and correcting the scans' times (section 9) took up about 1 cm more of the error while driving. Before that, matching every 20 cm or 11° with the sharper matching put the end pose of runs 12–14 (section 14) 2.3–3.1 cm from where it was measured by hand, against 3.8–4.9 cm with the defaults. On the Pi it takes about half a core. Each time it re-optimizes, every 2–3 s, it logs `num_threads: 50 exceeds maximum available ... 4`: SLAM Toolbox asks Ceres for 50 threads and gets 4, which is harmless. Its `/map` also shows what its latest scans see, so the planners plan round a fixed obstacle that isn't on the saved map once it's in view. Don't run it alongside `slam.launch.py`: both publish `map → odom`.

With the robot on the start mark and its nodes running (section 11), on the Pi:

```bash
ros2 launch robot_description localization.launch.py
```

`map:=<path>` loads a pose graph other than `~/maps/room` (given without its extension). It logs `Activating`. On the laptop, RViz with Fixed Frame `map`, a **Map** display on `/map` and a **LaserScan** display on `/scan` shows the scan on the map's walls. Started anywhere else, set the pose with RViz's **2D Pose Estimate** (click where the robot is and drag the way it faces), and the scan snaps onto the walls.

**Check:** drive a loop with teleop and come back to the mark. The scan stays on the walls, and `ros2 run tf2_ros tf2_echo map base_link` reads within a few cm and about 1° of where it started, while `odom → base_link` alone drifts. Measured on 29 November 2026, on the room mapped that day: back on ticks at the deck's front and rear edges after a loop, the map pose read 3 mm and 0.4° from where it started, and that includes how closely the robot was parked back. Started 44 cm ahead of the mark and turned slightly right, with its pose set by 2D Pose Estimate, it read 43 cm ahead and 6° right.

## 13. Driving to goals with Nav2

Nav2 plans a path on the saved map and drives it. It's the yardstick for our own stack (milestones 4 and 5): both drive the same goals and are compared on time and path length, and on what they do about what's in the way. `config/nav2.yaml` is Nav2's default config cut down to the servers `nav2.launch.py` starts, with lines marked `ours`: A* (NavFn) through the map's free space only, Regulated Pure Pursuit at 0.2 m/s, costmaps from `/scan` around the bumper's 12.7 cm radius (`robot_radius`, kept equal to `ROBOT_RADIUS_M` in `robot_nav.launch.py`), a goal tolerance of 5 cm and 14°, and a velocity smoother inside `robot.yaml`'s wheel limits. After the smoother, Nav2's collision monitor is the last guard before the wheels (`cmd_vel_smoothed` in, `/cmd_vel` out): its approach zone, a 13.7 cm circle (the bumper and 1 cm, as our safety stop), slows the robot to stay at least 1 s from touching anything the LiDAR sees, so it stops short of a hand but goes on past walls beside it. With anything already inside the circle, it holds the robot still, even turning away. The `rosdep install` line in section 2 installs it. It needs no map server, because localization publishes `/map`.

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

**Check:** started on the mark, all five goals are reached, each within 5 cm and 14.3° (0.25 rad), and the robot ends back on the mark. In Nav2's loopback simulator on the laptop, on the room's map, each took 16–33 s, with paths at most 18% longer than the straight lines. Measured on 30 November 2026: all five reached, each within 4.5 cm and 9.1° ([results](../results/README.md#navigation-nav)); goals 1–3 took 10–14 s longer than in the simulator, going round a person, a ledge and something in the way.

**Without the robot,** on the laptop, `sim.launch.py` runs Nav2's loopback simulator on the saved map: it drives by `/cmd_vel`, sees the map's walls, and publishes `map → odom → base_link` from the start mark, which [start_pose.py](../tools/start_pose.py) sends it each second until it scans (one sent while the two are still finding each other can be lost), so `nav2.launch.py`, `robot_nav.launch.py` and `goal_runs.py` run on it as on the robot. Install `ros-jazzy-nav2-loopback-sim` and `ros-jazzy-nav2-map-server` once. Keep it off the robot's network: in each terminal, `export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`, then `ros2 launch robot_description sim.launch.py` (`map:=<path>` for a map other than `~/maps/room`), and a navigation stack and RViz or `goal_runs.py` in others. One `Transform lookup failed` error at its start is the simulator looking before the robot's frames are up.

To drop a box in the robot's way, give the simulator's LiDAR a copy of the map with the box drawn in, while both planners keep the clean one: `python3 tools/add_box.py ~/maps/room ~/maps/room-box 0.85 -0.15 0.3` draws a 30 cm box centred at (0.85, −0.15) into `~/maps/room-box`, and `sim_map:=$HOME/maps/room-box` on `sim.launch.py` uses it; RViz shows it on `/sim_map`. The simulator's own LiDAR measures to a corner of each map cell it hits and can slip diagonally past a corner cell, so near corners it reads up to a cell (5 cm) long, and the robot comes that much nearer than it sees. So `sim.launch.py` publishes `/scan` from [exact_scan.py](../tools/exact_scan.py) instead, on each of the simulator's: the C1's 720 beams, each cast cell by cell to exactly where it enters a wall cell of the same map, to 12 m; `noise_m:=0.01` adds a normal error of 1 cm to each. RViz's **Publish Point** drops a 30 cm box where it's clicked, which only the LiDAR sees, like something put in the robot's way.

## 14. Driving to goals with our own planner and follower

Our own stack (milestones 4 and 5) is in `robot_nav`, started by `robot_nav.launch.py`:

- **Planner** ([cost_grid.hpp](../ros/robot_nav/include/robot_nav/cost_grid.hpp), [a_star.hpp](../ros/robot_nav/include/robot_nav/a_star.hpp)): keeps paths 15.7 cm from the centres of the map's wall cells, and of unmapped ones, which Nav2 only refuses to cross: the robot's 12.7 cm radius (the bumper's) and the follower's 3 cm margin. Until 9 December 2026 it kept half a 5 cm cell more, as a wall can lie anywhere in its cell; that shut gaps the robot drives through, and once left it unable to plan its way back from beside the couch (milestone 6). The follower sees in the LiDAR where a wall really lies. It makes cells within 35 cm of them dearer so paths keep to open space, and plans with A* from the robot's map pose to each `/goal_pose`, publishing the path on `/plan`. From a start nearer a wall than that, after teleop say, it climbs straight out first. On each new map, it plans again from the robot, more than 30 cm from the goal, and sends the new path if the old one is now shut, or the new one costs at least 0.5 less, about 0.5 m of open floor: localization's `/map` shows what its latest scans see, so a way something now blocks is planned round. Near-equal ways don't swap.
- **Follower** ([path_follower.hpp](../ros/robot_nav/include/robot_nav/path_follower.hpp)): pure pursuit. It turns on the spot, at up to 1.5 rad/s, while the path is more than 45° off, then steers toward the path 0.4 m ahead at 0.4 m/s, with 15 cm or more between the bumper and whatever's beside the next 60 cm of path, falling to 0.2 m/s at 10 cm, and slower on turns tighter than 0.57 m. (Until 10 December 2026 it cruised at 0.2 m/s, as Nav2 in the comparison.) Near the goal it goes no faster than it can stop from by the goal, braking at 0.4 m/s² after its 90 ms lag, so it starts braking about 24 cm out. It drives to within 1 cm of the goal, or 5 cm once the goal is beside or behind it rather than circle back for it, then turns on the spot to the goal's heading, slowing as it nears it so the ramp's stop lands on it, and stops turning within 1°, once it turns slowly enough that the ramp's stop ends there too: a localization correction can bring the goal within reach while pure pursuit turns at full rate toward it, and stopping the command then left it 12° past goal 1's heading on 9 December. Then it waits 1 s, for localization to match a scan taken standing still (section 12), and if the goal is then 1–5 cm ahead or behind, creeps straight to it at 5 cm/s, once ([goal_settler.hpp](../ros/robot_nav/include/robot_nav/goal_settler.hpp)); only then does it log `At the goal`, with how far off it ended, and publish the goal on `goal_reached`; a path it drops (below) goes on `goal_dropped`. A new path to the same goal, a replan, keeps what it remembers of bumper hits, and its 10 s without headway, counted as what's left of the path not getting 5 cm shorter. Its map pose shows a turn about 90 ms late, so it steers by the heading the robot will have by then: without that, it turned about 4° past. A localization correction that moves it over 5 cm off while it turns sends it back. Driving, it never turns faster than 1 rad/s: near the goal, where pure pursuit's arc tightens, it slows instead. Speeds ramp at 0.5 m/s² and 4 rad/s², inside `robot.yaml`'s wheel limits. It waits while the robot's map pose or the scan is over 0.5 s old. Once done, at the goal or on an empty or dropped path, it sends a last zero, which also clears a Pico stop, then goes quiet so teleop can drive.
- **Avoidance** ([local_planner.hpp](../ros/robot_nav/include/robot_nav/local_planner.hpp)): the planner's map shows what the LiDAR sees only every few seconds, if at all, so each tick the follower checks pure pursuit's command against the LiDAR's echoes within 1.5 m, moved on by odometry since the scan: driven for 2 s within the ramp's limits, but no further than 0.4 m, where it will have steered again, or the goal, it must keep the bumper as far from every echo as the path itself is over the next 0.4 m, less 1 cm, and between 3 and 10 cm, so it can't cut a corner nearer than the path goes. Once something blocks the path within 1 m ahead, or the command doesn't keep that, it picks instead from 105 speed and turn pairs (5 speeds up to pure pursuit's, 21 turn rates up to 1 rad/s), each driven the same way. Of those that keep 2.5 cm, so it can slide past what's beside it, it takes the one that gets furthest toward the first clear path point past what blocks the path, by the driving distance round the echoes, facing the way round and with room to spare. As in Nav2's costmap, ground within 10 cm of an echo counts up to 3 times its length, and each move pays for its own, so it gives what's in the way room where there's space, yet takes a narrower gap rather than go far round. Turning on the spot is one, so it turns while it waits. Already nearer than 2.5 cm, a person having stepped close say, a move may pass 0.5 cm nearer but must end no nearer. Getting no further along the path for 10 s, standing still or sliding along something that shuts it, drops the path with `Blocked: no further along the path`; the planner plans round it only once its map shows it (above).
- **Bumper** ([bumper_recovery.hpp](../ros/robot_nav/include/robot_nav/bumper_recovery.hpp)): the LiDAR's plane is 15 cm up, so the bumper finds anything lower, and the Pico stops the motors. The follower then backs straight up 20 cm at 0.08 m/s (4 s at most), which the firmware allows until it's sent zero, then sends zero, which clears the Pico's stop once the bumper is free, and carries on. How far it's backed is measured by odometry, as the map pose jumps when SLAM or localization corrects it: until 9 December 2026 it was measured on the map, and while exploring, a correction at the moment of a hit ended two of five back-ups after 1 cm. It remembers the bumper's front arc where it hit, on the map, and goes round it like an echo until it drops a path. It also sends the arc on `bumper_hits`, and the planner keeps it as a wall until it restarts, or can't get back to the start from exploring, so on the next map a path through it is planned round, and any goal it shuts off, past a ledge say, is left. A new path, or the path ending, doesn't cut a back-up short, as the bumper may still be pressed. Still pressed 2 s after backing up, or any other Pico stop (a stall, low battery), drops the path; while exploring, a goal dropped on a low battery ends exploring rather than counting as tried.
- **Safety stop** ([safety_stop.hpp](../ros/robot_nav/include/robot_nav/safety_stop.hpp), [safety_stop_node.cpp](../ros/robot_nav/src/safety_stop_node.cpp)): the last guard before the wheels. The follower publishes `cmd_vel_nav`, and this node relays it to `/cmd_vel`, sending zero instead when the command would bring the bumper within 1 cm of an echo before the robot could stop: driving on for the scan's age, from the start of its sweep, and a period, then braking at 0.5 m/s². Already within 1 cm, it stops any move that gets nearer. Turning on the spot always passes, and reversing is checked behind. It also sends zero when the scan is over 0.5 s old, and 0.2 s after the follower falls silent while moving. Ctrl+C on the launch, or closing its terminal, sends zero before it exits.

Don't run it alongside `nav2.launch.py`: both answer `/goal_pose` and drive. With localization running (section 12), on the Pi:

```bash
ros2 launch robot_description robot_nav.launch.py
```

Send goals from RViz's **2D Goal Pose** or with `goal_runs.py`, as in section 13, into `~/<YYYY-MM-DD>-runNN-ours.csv` on the Pi. A goal within 18 cm of a wall or of unmapped space is refused with a warning, and the robot stops: any nearer and the follower couldn't keep its margin there.

To try a guard by hand, drive teleop through it rather than straight to the wheels, at 0.2 m/s, with no goal running: with `robot_nav.launch.py` running, on the Pi,

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.2 -r cmd_vel:=cmd_vel_nav
```

and for Nav2's collision monitor, with `nav2.launch.py` running instead, `-r cmd_vel:=cmd_vel_smoothed`. Hold `i` to drive at a wall, or at a hand in front of the LiDAR: the robot stops short. Teleop repeats its command only while a key is held, so let go to stop: our safety stop zeroes the wheels 0.2 s after the last one. Turning on the spot always passes.

**Check:** started on the mark, all five room goals are reached: the robot arrives within 1 cm of each (5 cm if it passes beside it), then turns to within 1° of its heading. In the loopback simulator on the laptop, on the room's map, it reached all five in 103.0 s over 14.8 m, each within 1.9 cm and 1.8° (short of each heading, as the simulator turns at once), or 0.9 cm with the 1 cm arrival, against Nav2's 104.4 s over 14.9 m there, and came no nearer a wall than 5.6 cm (Nav2: 10.0 cm). On `room-box`, the map with the box above, it went round the box and reached all five in 104.3 s over 15.1 m (Nav2: 104.2 s over 15.4 m), at worst 2.4 cm from it, through the gap between its corner and a wall, which leaves 4.5 cm a side (Nav2: 6.5 cm, round its other side). Driven by teleop at a wall at 0.2 m/s, the safety stop stopped it 5.8 cm short (Nav2's collision monitor: 2.2 cm). Measured on 30 November 2026, with milestone 4's follower and goal 2 where it was then, back to back with Nav2 in the cleared room: all five reached in 122.9 s over 18.42 m, against Nav2's 122.0 s over 18.46 m, and once still it stood within 6.7 cm and 4.8° of each goal (Nav2: 4.4 cm and 14.1°); at goal 3 it had arrived within 5 cm, and its map pose moved to 6.7 cm while it turned to the heading. It stopped for a person stepping in front and carried on once they stepped aside ([results](../results/README.md#navigation-nav), [milestone 4](milestone-4.md)). Measured on 7 December 2026, three tours round the globe and the thin obstacle (runs 12–14): all five reached each time, in 114.0–118.2 s over 17.4–17.5 m, within 0.4–4.4 cm of each goal by its map pose and 3–4° of its heading, as it turned about 4° on after it stopped turning, before the follower allowed for its lag. Measured by hand, it ended 4.7–6.7 cm from the start mark, against 7–10 cm before, when it stopped up to 5 cm short of each goal; the rest is localization. Runs 15–17, the same day, with the follower allowing for its lag and section 12's new localization settings, but still the 2 cm arrival: all five reached each time, in 112.9–118.9 s over 16.9–17.3 m, within 1.1–2.6 cm of each goal and 0.0–0.9° of its heading. By hand it ended 3.6–4.5 cm from the mark, each time 3–4 cm forward and 2 cm right: about 1.4 cm of that from stopping short, which led to the 1 cm arrival, and the rest localization's, under half a map cell. Runs 18–20, the same day, with the 1 cm arrival: all five reached each time, in 110.5–116.1 s over 16.3–16.7 m, within 0.2–2.8 cm of each goal (median 0.5 cm) and 0.2–0.6° of its heading; the 2.8 cm came from our EKF moving the pose 3.8 cm while the robot stood at goal 3. By hand it ended 2.5–3.0 cm from the mark, nearly all of it forward. Measured on 8 December 2026, runs 01–03, with our EKF no longer moving the position (section 8): all five reached each time, in 111.9–114.4 s over 16.6–17.2 m, within 0.3–1.3 cm of each goal (median 0.4 cm) and 0.0–0.9° of its heading, and the pose held still at all 15 goals (`tools/standing_drift.py`). By hand it ended 3.2 cm from the mark each time, 2.5–3 cm forward and 1–2 cm right: localization's. Measured on 9 December 2026, runs 01–03, with the scans re-stamped (section 9), localization matching while still (section 12) and the follower settling at each goal, but still slowing over the last 0.4 m: all five reached each time, in 113.5–119.5 s over 16.3–17.3 m, within 0.2–1.1 cm of each goal (median 0.6 cm) and 0.0–1.6° of its heading, but for 11.8° at run 01's goal 1, which led to the turn-rate check above. By hand it ended 0–0.5 cm forward of the mark and 1.5–2 cm right; the creep, straight along the heading, can't take up the sideways part, which is localization's on this map. Goal 2's path went south of the globe's stand, about 0.6 m further, on 11 of the 22 tours since 7 December: the stand is on the planner's map through localization's scans, and the gap north of it, beside the couch, costs A* about as much as the way round, so a cell either way decides it. In the simulator on the room's map, with the faster approach and the rest above, it took 20.0, 21.4 and 13.4 s to goals 1, 2 and the mark, against 24.4, 24.6 and 15.5 s, each within 0.6 cm; on `room-box`, all five in 96.1 s, against 102.7 s at the end of milestone 5.

## 15. Exploring a room

With `explore:=true`, `robot_nav.launch.py` explores on its own (milestone 6): SLAM Toolbox maps from nothing (section 10), and our planner chooses where to go.

- **Frontiers** ([frontiers.hpp](../ros/robot_nav/include/robot_nav/frontiers.hpp)): on each map, every second, the free cells beside unmapped ones, in clusters of at least 6 cells (30 cm). Unmapped specks in open floor, with at least 5 free neighbours of their 8, count as floor, as SLAM's rays leave them and each would otherwise be an obstacle the robot's size. Each frontier's goal is the cell within 50 cm of it that A*, from the robot, reaches most cheaply, of those the robot could drive straight on into it from, if unmapped space is floor: floor seen through furniture's legs or a window is left.
- **The explorer** ([explorer.hpp](../ros/robot_nav/include/robot_nav/explorer.hpp)), in the planner: the cheapest frontier's goal, kept until the frontier goes, the robot is within 15 cm of it or the follower drops it, so it drives on without stopping at each. Each place is tried once; a frontier still there after a visit gets a goal further along it. Once four maps in a row offer nothing, or after 15 minutes (`explore_time_s`), it logs `No frontier left` or `Out of time` and goes back to where it started, trying again on each map for up to a minute once it can't, then logs `Explored, and back at the start`. Frontiers more than 8 m from the start (`explore_max_distance_m`) are left. A goal sent from RViz ends exploring.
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
python3 tools/map_compare.py ~/maps/<YYYY-MM-DD>-explore-NN ~/maps/room
```

`map_compare.py` fits the explored map onto the other by its walls, then gives the share of the other's floor it knows, and how far its walls lie from the other's.

**In the simulator,** make the world closed first: a saved map is open to unmapped space wherever the LiDAR saw past something, and the simulated robot would drive out into nothing. `python3 tools/seal_map.py ~/maps/room ~/maps/room-sealed` makes unmapped space wall but for specks. Then `sim.launch.py explore:=true sim_map:=$HOME/maps/room-sealed`, which starts SLAM Toolbox in place of the simulator's `map → odom`, and `robot_nav.launch.py explore:=true`.

To try a change out, [sim_explore.py](../tools/sim_explore.py) does all that, start to finish, for several worlds at once, and prints a row for each: how long it explored and took to get back, its path, top speed and goals, how much of its way it had already been, the share of the floor it can reach that it mapped, how near the walls its centre came, and how far from its start it ended. On the laptop, with the workspace built and sourced:

```bash
python3 tools/leaky_map.py ~/maps/2026-12-09-explore-07 ~/maps/room2-leaky
python3 tools/sim_explore.py ~/maps/room-sealed ~/maps/room2-leaky
```

`leaky_map.py` makes a world from a saved map as `seal_map.py` does, but with hollow furniture and gaps in its walls, as a real room's LiDAR sees into furniture and out of windows; solid worlds hid what that does to exploring. Each run's logs and bag go in `~/sim/`, and it takes about 2 minutes, on ROS domains of its own (60 up), off the robot's network.

**Check:** started on the mark with no map, it explores, setting off at once, and comes back to the mark; the map covers the room. In the simulator on 9 December 2026, on `room-sealed` and two worlds made from it with `add_box.py` (a wall across the room's southern part with a 70 cm doorway, and an L-shaped dead end), it mapped 95.4–95.8% of the floor in 135–214 s, with walls within a cell of the world's, and came back to within 1.0 cm of the start each time ([milestone 6](milestone-6.md)). With a box dropped 0.8 m ahead of it by Publish Point, it went round it and replanned once SLAM had mapped it, and after the return it drove to a goal 2.5 m away in 15.4 s. On the robot on 9 December (run 02, [results](../results/README.md#exploring-maps)), in the room with its furniture moved, it explored for 6 min 40 s, mapped 97.0% of the room's floor, came back to 1.5 cm from the mark by hand, and then drove to a clicked destination; 10 of its 28 goals, and 16 bumper hits, went on two places past ledges, before bumper hits were kept as walls. On run 03, with them kept, 5 hits shut both places, and no goal was dropped, but it couldn't then plan its way back from the gap between the couch and the wall: the planner then kept half a cell more from walls. On run 06, keeping 15.7 cm, it explored for 4 min 23 s over 29.4 m, mapped 97.2% of the floor, went round a box put on its path, and came back to 0.2 cm from the mark by hand; three back-ups measured 20.2 cm, and a fourth ended at 3.5 cm with its path, which a back-up now outlasts. On run 07, in a second room of about 11 by 12 m it had never been in, it explored for 11 min 17 s over 94.2 m and came back to 1 cm from the mark. On 10 December, leaving what it can't reach and at up to 0.4 m/s, it explored the first room twice, in 88 and 85 s, and ended exactly on the mark both times.

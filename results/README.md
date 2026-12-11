# Results

The data behind the numbers in the [milestone write-ups](../docs/), from PID tuning to exploring a room.

Files are named by date, run number and what was tested or changed, and a run's files share a name. Run numbers count up within a folder. In the PID, safety and teleop runs, `no-load` means the wheels were lifted and `fingers-on` that a finger pressed lightly on each.

## PID speed loop ([pid/](pid/))

Logged at 50 Hz in the firmware's speed test mode (`kMode = Mode::kSpeedTest`, [firmware/src/bench/motor_tests.cpp](../firmware/src/bench/motor_tests.cpp)). Columns: `t_ms` (since the test started), `target` (rev/s, see below), then each wheel's measured speed (rev/s, the average over the last 20 ms) and motor power (PWM fraction, -0.95 to +0.95). Plot with:

```bash
python3 tools/plot_pid.py <input.csv> <output.png> "<title>"
```

Every run: 12 V bench supply with a 1.5 A limit, and the test sequence target forward for 3 s, stop for 1 s, minus target for 3 s.

**What `target` means changed between runs:**

- Runs 01–03: the commanded target, which jumps in a single step.
- Runs 04–06: the ramped setpoint for the end of the coming 20 ms. Each measured speed covers the previous 20 ms, so the two are about 30 ms apart, and during ramps the charts make the wheels look about 0.15 rev/s behind when they were really on the ramp or slightly ahead of it.
- Runs 07–08: the ramped setpoint at the middle of the 20 ms the speed was measured over, so the two line up in time.

Run 09's file names this column `setpoint`; it means the same as in runs 07–08.

| Run | Controller | Load, target | Result |
| --- | --- | --- | --- |
| [01](pid/2026-11-09-run01-no-load-0.5rps-first-gains.png) ([CSV](pid/2026-11-09-run01-no-load-0.5rps-first-gains.csv)) | Feedforward 0.35, kP 0.3, kI 1.5 | No load, 0.5 rev/s | Reached 0.5 rev/s in about 70 ms and settled in about 120 ms; one sample overshot to 0.566. Both wheels averaged 0.50. |
| [02](pid/2026-11-09-run02-fingers-on-0.5rps-first-gains.png) ([CSV](pid/2026-11-09-run02-fingers-on-0.5rps-first-gains.csv)) | As run 01 | Fingers on, 0.5 rev/s | Both wheels still averaged 0.50. The second wheel needed about 0.22 power, against about 0.19 unloaded, and sat at 0.47–0.48 rev/s for about 0.5 s before the integral caught up: kI on the slow side. |
| [03](pid/2026-11-09-run03-no-load-1.0rps-higher-ki.png) ([CSV](pid/2026-11-09-run03-no-load-1.0rps-higher-ki.csv)) | kI raised to 3.0 | No load, 1.0 rev/s | Steady speed exact (1.001 rev/s at 0.350–0.356 power), but it overshot to 1.19 (19%) and took about 600 ms to settle: the integral builds up during the sudden step and then unwinds slowly. |
| [04](pid/2026-11-09-run04-no-load-1.0rps-ramp.png) ([CSV](pid/2026-11-09-run04-no-load-1.0rps-ramp.csv)) | Plus a 5 rev/s² ramp on the target | No load, 1.0 rev/s | Overshoot down from 19% to 11% (peak 1.11 in both directions); about 500 ms to settle. The chart's apparent lag behind the ramp is the logging offset described above. |
| [05](pid/2026-11-09-run05-no-load-1.0rps-accel-feedforward.png) ([CSV](pid/2026-11-09-run05-no-load-1.0rps-accel-feedforward.csv)) | Plus acceleration feedforward, kA 0.025 (hand estimate) | No load, 1.0 rev/s | Settled in about 280 ms instead of 500, but the peak stayed at 1.11. At the time this was put down to kA; run 06 showed the real cause was timing. |
| [06](pid/2026-11-09-run06-no-load-1.0rps-measured-gains.png) ([CSV](pid/2026-11-09-run06-no-load-1.0rps-measured-gains.csv)) | Measured per motor (see motor identification): kS 0.01, kV 0.35, kA 0.017, kP 0.28, kI 5.5 | No load, 1.0 rev/s | Same 1.11–1.13 peak, so kA was not the cause. The real cause was timing: the controller compared each speed reading, an average over the last 20 ms, with the setpoint for the end of the next 20 ms, so during ramps it pushed the wheels about 0.15 rev/s ahead. A simulation using the measured motor model reproduced this run (peak 1.119, settled about 260 ms). |
| [07](pid/2026-11-09-run07-no-load-1.0rps-aligned-timing.png) ([CSV](pid/2026-11-09-run07-no-load-1.0rps-aligned-timing.csv)) | As run 06, with the timing aligned | No load, 1.0 rev/s | Peak 1.011 in both directions, one encoder step (0.02 rev/s) above the target, so no real overshoot. The wheels follow the ramp within 0.035 rev/s and are settled when it ends, about 230 ms after the command. Steady speed 1.000 on both wheels, matching the simulation. |
| [08](pid/2026-11-09-run08-fingers-on-1.0rps-aligned-timing.png) ([CSV](pid/2026-11-09-run08-fingers-on-1.0rps-aligned-timing.csv)) | As run 07 | Fingers on, 1.0 rev/s | Held both wheels at 1.000 rev/s, the second taking about 0.38 power against 0.35 unloaded. Worst sample 3% slow and none beyond 4%, against run 02's worst of 7% with 3 samples beyond 4% (as a fraction of each run's target; finger pressure can't be matched exactly between runs). No visible dips. |
| [09](pid/2026-11-09-run09-no-load-1.0rps-split-into-modules.png) ([CSV](pid/2026-11-09-run09-no-load-1.0rps-split-into-modules.csv)) | As run 07, after splitting the firmware into modules | No load, 1.0 rev/s | Same as run 07: peak 1.011, steady 1.000 at 0.349 power, worst ramp tracking error 0.023. |

Runs 01 and 03 were copied from the serial output in the terminal; the rest are from PuTTY logs.

## Motor identification ([sysid/](sysid/))

Open-loop test from the firmware's identification mode (`kMode = Mode::kSysIdTest`): slow power ramps to ±0.6 over 10 s, then steps to ±0.5 power, logged at 50 Hz with columns `t_ms`, `phase`, `power`, `first_speed`, `second_speed`. Fit with:

```bash
python3 tools/fit_motor.py <log.csv> <chart.png>
```

The script also saves its printed numbers next to the chart, as a `.txt` with the same name.

The model is `power = kS * sign(v) + kV * v + kA * a`, as in WPILib SysId. kS and kV come from the slow ramps, and kA from the step response's time constant (kA = kV * tau). PI gains use IMC (lambda) tuning: kP = kA / (lambda + delay), kI = kV / (lambda + delay).

| Run | Motor | kS (power) | kV (power per rev/s) | kA (power per rev/s²) | Time constant | Dead time | Gains used (lambda = 2 x delay) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| [01](sysid/2026-11-09-run01-no-load-both-motors.png) ([CSV](sysid/2026-11-09-run01-no-load-both-motors.csv), [numbers](sysid/2026-11-09-run01-no-load-both-motors.txt)) | First | 0.012 | 0.345 | 0.0174 | 50 ms | 11 ms | kP 0.277, kI 5.48 |
| | Second | 0.010 | 0.349 | 0.0171 | 49 ms | 11 ms | kP 0.272, kI 5.54 |

Wheels lifted, 12 V bench supply with a 1.5 A limit. The ramp fits have an RMS error of about 0.005 power. At 0.5 power the first wheel ran 2.9% faster forward than backward (1.454 against 1.413 rev/s); the second only 0.4% (1.432 against 1.425). The fit averages each wheel's two directions, and the integral term absorbs the rest. The 11 ms dead time is mostly the speed reading averaging over each 20 ms window. The hand estimate of kA used in run 05, 0.025, was about 45% too high.

## Safety checks ([safety/](safety/))

Logged at 50 Hz in the firmware's safety test mode (`kMode = Mode::kSafetyTest`): both wheels run at 1.0 rev/s for 8 s, then stop for 2 s, repeating for 60 s, so each stop can clear before the next check. Columns as the PID logs, plus `battery_volts` (filtered) and `stop` (the active stop reason). Bench test 6 in [docs/bench-tests.md](../docs/bench-tests.md) describes the checks. Plot with `python3 tools/plot_safety.py <input.csv> <output.png> "<title>"`.

| Run | Checks done | Result |
| --- | --- | --- |
| [01](safety/2026-11-09-run01-no-load-1.0rps-bumpers-and-holds.png) ([CSV](safety/2026-11-09-run01-no-load-1.0rps-bumpers-and-holds.csv)) | Bumpers, several times; a wheel held by hand | Every bumper press stopped both motors at once and cleared at the next pause. Holding a wheel saturated its power at 0.95 and hit the bench supply's 1.5 A limit; the supply's voltage then sagged from 11.9 to about 10.7 V and the low-battery cutoff stopped the motors, about 1 s in. The wheel was still turning at about 0.45 rev/s, so the stall check (below 0.05 rev/s for 0.5 s) didn't trigger. |
| [02](safety/2026-11-09-run02-no-load-1.0rps-battery-and-stall.png) ([CSV](safety/2026-11-09-run02-no-load-1.0rps-battery-and-stall.csv)) | Supply lowered to 10.3 V; wheels held by hand; an encoder's ground unplugged (not in this log) | Lowering the supply stopped both motors at 10.50 V (filtered) with the wheels at full speed, and it cleared once the supply was back above 11.0 V. Each firm hold stopped the wheel within about 0.3 s, through the low-battery cutoff again: the 1.5 A limit sags the supply faster than the 0.5 s stall check. Unplugging an encoder's ground mid-run, so its speed reads 0 at high power, triggered the stall check (seen in PuTTY; not in this log). |

Wheels lifted, 12 V bench supply with a 1.5 A limit, battery voltage read through the 33k/10k divider from the same supply.

## Teleop ([teleop/](teleop/))

Keyboard driving through `pico_bridge` (`ros/pico_bridge`), recorded with `ros2 bag record /cmd_vel /joint_states /battery /rosout` into `~/robot_ws/bags/` (outside the repo). Convert with `python3 tools/plot_teleop.py <bag dir> <output.csv> <output.png> "<title>" 0.068 0.20` (ROS 2 sourced); the drive geometry comes from `ros/robot_description/config/robot.yaml`, and the trailing `0.068 0.20` overrides it with the wheel diameter and separation these runs were driven with. Columns: `t_ms` (counted from the first wheel reading, 20 ms per Pico status), each wheel's commanded and measured speed (rev/s; commands rebuilt from `/cmd_vel` with the bridge's 1 s timeout), and `battery_volts`. Left wheel is the first motor, neither reversed. Every run: wheels lifted, 12 V bench supply with a 1.5 A limit, keyboard at 0.1 m/s and 0.5 rad/s.

**WSL's clock steps backwards.** Inside WSL the system clock runs fast and is pulled back to Windows time about every 30 s, by 0.6–2.4 s. Every ROS timestamp on the laptop jumps back with it, so a recording read in timestamp order interleaves the next second or two with the previous one: in the first charts this looked like the wheels flicking between two speeds. The data itself was always in order (a live subscriber saw no reordering, and a fake Pico on a pseudo-terminal reproduced it with no hardware). `plot_teleop.py` therefore reads recordings in file order and counts time from the Pico's 20 ms status rate. Disabling Ubuntu's own time sync (`systemd-timesyncd`) roughly halved the jumps but didn't remove them. The Pi runs native Ubuntu, so this only affects the laptop.

| Run | Driving | Result |
| --- | --- | --- |
| [01](teleop/2026-11-09-run01-no-load-keyboard.png) ([CSV](teleop/2026-11-09-run01-no-load-keyboard.csv)) | Forward, backward, turns on the spot and arcs | Both wheels followed every command. |
| [02](teleop/2026-11-09-run02-no-load-keyboard-and-bridge-stop.png) ([CSV](teleop/2026-11-09-run02-no-load-keyboard-and-bridge-stop.csv)) | As run 01, then the bridge stopped mid-drive | Both wheels followed the commands. Stopping the bridge (Ctrl+C) mid-drive stopped the wheels through the Pico's 250 ms command timeout, as seen on the bench; the recording ends with the bridge, so it isn't in the data. |
| [03](teleop/2026-11-09-run03-no-load-keyboard-and-bumper.png) ([CSV](teleop/2026-11-09-run03-no-load-keyboard-and-bumper.csv)) | Driving with two bumper presses | Each press stopped both wheels while the command continued; the bridge logged the stop and the clear, and driving resumed. |
| [04](teleop/2026-11-09-run04-no-load-keyboard-quick-switching.png) ([CSV](teleop/2026-11-09-run04-no-load-keyboard-quick-switching.csv)) | 60 s with quick key switching | Both wheels followed every change. |

## IMU ([imu/](imu/))

The MPU-6050 published by `pico_bridge` on `/imu/data_raw` at 50 Hz (±4 g, ±500 °/s, ~44 Hz filter; 10 Hz since 26 November, see [square tests](#square-tests-squares)), recorded on the Pi with `ros2 bag record /imu/data_raw /joint_states` into `~/bags/` (outside the repo). Convert with `python3 tools/imu_bag_to_csv.py <bag dir> <output.csv>` (ROS 2 sourced). Columns: `t_s` (from the first message), `ax ay az` (m/s²) and `gx gy gz` (rad/s), in the chip's axes (X robot right, Y forward, Z up), with the bridge's start-up gyro offset already removed. Every run: on the battery, motor switch off, on a table.

| Run | Test | Result |
| --- | --- | --- |
| [01](imu/2026-11-23-run01-still-172s.csv) | 172 s untouched | Gyro variance 3.7–4.5 × 10⁻⁷ (rad/s)², accel variance 1.9–5.3 × 10⁻⁴ (m/s²)²; the largest accel one is the bridge's covariance default (its gyro default is the driving value, under odometry noise below). Gravity reads 9.29 m/s², 5.6% low. The gyro Z offset left after the 1 s start-up measurement drifted between −0.02 and −0.06 °/s, which is −5.5° of heading over the run if uncorrected. Samples 20.0 ± 0.2 ms apart. |
| [02](imu/2026-11-23-run02-three-left-turns-by-hand.csv) | Three left turns by hand, from and back to a straight edge | 1082.7° integrated for 1080° (0.25%, within how well the turns could be lined up by hand), at up to 98 °/s. No yaw scale correction needed at this resolution. |

## Odometry calibration ([odometry/](odometry/))

`tools/odom_drive.py` drove a set distance or angle by `/odom`, stopped, and printed where `/odom` thought the robot ended; each run was then measured on the floor. (It now steers by our EKF's `odom → base_link` and prints `/odom` alongside.) Straight runs went 1 m along a strip of masking tape, measured at a flag on the deck's front centre (and one on its rear centre, from run 2). Spins were two full turns on the spot; the flag's straight-line distance d from its starting tick gives the extra angle, 2·asin(d / 2R) with R = 120 mm, the deck's radius. Every run: on the battery (11.35 V), on a hard floor, bumper arc not fitted yet. Each run and its reading: [2026-11-25-floor-calibration.csv](odometry/2026-11-25-floor-calibration.csv).

| Wheels in robot.yaml | Straight 1 m: measured ÷ `/odom` | Two turns: measured ÷ `/odom` |
| --- | --- | --- |
| Caliper: 68.0 mm diameter, 180 mm apart (runs 1–7) | 0.983–0.987 (3 runs) | 1.040–1.042 (4 runs, left and right alike) |
| Floor: 67.0 mm, 170.4 mm apart (runs 8–12) | 0.998 (2 runs) | 1.001–1.002 (3 runs) |

The floor values come from the averages of runs 1–7: the wheels roll as if they were 67.0 mm across, probably because the tyres flatten under the robot's weight, and the robot turns as if they were 170.4 mm apart, not the 180 mm between the tyre centres, probably because the tyres grip nearer their inner edges. The tape readings were to the nearest 1/8 in (3 mm, 0.3% of a metre), so the remaining 0.2% is at the limit of what these runs can show. The sideways drift on the straight runs went both ways (29 mm right to 3 mm left) and didn't turn the robot, so it came from lining up the start, not from unequal wheels.

## Odometry and IMU noise

Recorded on the Pi with `ros2 bag record -o ~/bags/odom_noise_2026-11-25 /odom /joint_states /imu/data_raw /cmd_vel /battery` (outside the repo): 30 s untouched, then `tools/odom_drive.py` driving 1 m forward and back twice, and two full turns each way twice, with the floor-calibrated wheels. One more drive ran with the motor switch off, so it didn't move and doesn't count. Measured with `python3 tools/odom_imu_noise.py <bag dir>` (ROS 2 sourced), which drops each run's first second and last half second and takes each reading's spread about that run's own average.

| Reading | Still | Straight at 0.1 m/s | Spinning at 0.5 rad/s |
| --- | --- | --- | --- |
| `/odom` speed | 0 | 1.5 × 10⁻³ m/s (variance 2.2 × 10⁻⁶) | 1.4 × 10⁻³ m/s |
| `/odom` turn rate | 0 | 1.8 × 10⁻² rad/s (variance 3.1 × 10⁻⁴) | 1.7 × 10⁻² rad/s |
| Gyro z | 5.6 × 10⁻⁴ rad/s (variance 3.2 × 10⁻⁷) | 2.0 × 10⁻² rad/s (variance 4.1 × 10⁻⁴) | 1.8 × 10⁻² rad/s |

- **The odometry's spread is the encoders' rounding.** One count in a 20 ms reading is 4.3 mm/s of wheel speed, and the two wheels' counts differ by one now and then, which is 0.025 rad/s of turn rate. It isn't real wobble: the odometry's and the gyro's turn rates differ by 2.8 × 10⁻² rad/s, the spread of two independent readings.
- **The gyro is about 35 times noisier while driving than still,** from the motors' vibration.
- **The covariance defaults are the straight-run values:** `wheel_odometry`'s `linear_velocity_variance` 2.2 × 10⁻⁶ and `angular_velocity_variance` 3.1 × 10⁻⁴, and `pico_bridge`'s `gyro_variance` 4.1 × 10⁻⁴. The still value it replaced, 4.5 × 10⁻⁷, made the gyro look 1,000 times better than it is while driving.
- **The gyro reads about 0.4% low.** It read 0.35–0.41% less than `/odom` on all four spins (720.4° against 722.9°, for example), and `/odom` is within about 0.1% of the floor measurements. The hand turns in IMU run 02 read 0.25% high. Both are well within the chip's ±3% sensitivity tolerance, so the gyro isn't rescaled. This was with the 44 Hz filter, which let motor vibration alias; with the 10 Hz filter the gyro agrees with the floor (square tests, run 04).

## Square tests ([squares/](squares/))

The drift test for milestone 2, after UMBmark. `python3 tools/odom_drive.py square 1.0` drives four 1 m sides at 0.1 m/s, each followed by a 90° turn on the spot at 0.5 rad/s, to the left (`square -1.0` turns right), stopping fully between moves. The deck carries a flag on its front edge and one on its rear edge, 240 mm apart with the turning centre midway, each set on a tape mark at the start. Afterwards each flag's distance from its own mark is measured in mm, along (+ ahead) and across (+ right). The robot's turn past whole turns is atan2(rear across − front across, 240 + front along − rear along), and where it ended is the flags' midpoint.

Each session was recorded with `ros2 bag record /odom /odometry/filtered /ekf/odom /imu/data_raw /cmd_vel /ekf/gyro_bias /battery /joint_states` into `~/bags/` (outside the repo) and compared with `python3 tools/end_pose_errors.py <bag dir> results/squares/<floor csv>` (ROS 2 sourced). Each floor CSV lists the measured drives by their order in the recording, counting from 0, with the four flag readings. The tool prints each estimate's turn and end error for each drive, and how far each turn and side ran past its target by our EKF. To score a change to our EKF on these recordings, give it a third argument: the poses from `ros2 run robot_ekf ekf_replay <bag dir>` ([pi-setup section 8](../docs/pi-setup.md#8-frames-wheel-odometry-and-the-ekf)), which then stand in for `/ekf/odom`. Files are named by date, run number and what changed. Every session: three squares each way (run 05: one), on the battery, on a hard floor.

| Run | What changed | Robot ended, from its start | Our EKF | robot_localization | `/odom` |
| --- | --- | --- | --- | --- | --- |
| [01](squares/2026-11-25-run01-first-ekf.csv) | First version of our EKF; `odom_drive.py` steers by `/odom`, from the laptop | 72 mm, 5.7° | −3.11° (spread 1.22), 29.7 mm | −2.16° (1.89), 24.8 mm | −2.89° (1.29), 30.8 mm |
| [02](squares/2026-11-25-run02-turn-aware-ekf-and-ramps.csv) | Our EKF learns the gyro's offset only while not turning; `odom_drive.py` ramps its speed | 68 mm, 4.2° | −1.28° (1.24), 12.5 mm | −2.05° (1.14), 27.3 mm | −3.03° (1.30), 44.1 mm |
| [03](squares/2026-11-26-run03-steered-by-ekf-on-the-pi.csv) | Our EKF publishes `odom → base_link`; `odom_drive.py` steers by it, on the Pi, and stops 11 mm and 1.9° short | 2.7 mm, 0.12° | +0.75° (0.09), 21.2 mm | −0.92° (2.62), 33.2 mm | −1.35° (1.57), 29.1 mm |
| [04](squares/2026-11-26-run04-gyro-filter-10hz.csv) | Gyro filter 10 Hz instead of 44 Hz; stops 14 mm and 2.8° short | 1.5 mm, 0.08° | +0.17° (0.05), 7.9 mm | −1.04° (1.49), 24.9 mm | −1.52° (1.39), 28.2 mm |
| [05](squares/2026-11-27-run05-gyro-recheck.csv) | Nothing: a recheck on another day, one square each way | 1.8 mm, 0.16° | +0.44° (0.16), 8.0 mm | −0.80° (1.38), 15.5 mm | −2.48° (0.91), 33.9 mm |
| [06](squares/2026-11-28-run06-fresher-pose.csv) | Our EKF releases each reading once both sensors catch up, about 40 ms sooner; the bridge stamps each line as it arrives; still stops 14 mm and 3.0° short | 1.2 mm, 0.10° | −0.92° (0.19), 14.5 mm | −1.25° (1.15), 22.1 mm | −1.89° (1.96), 36.3 mm |

Each estimate's mean turn error per square, positive when it counted more turn than the robot made, with its spread (sample standard deviation) over the session's squares; then the mean distance between where it said the robot ended and where it did.

- **Run 01:** the recording's first three left squares (drives 0–2) were measured less carefully and aren't listed; drive 8 was stopped part-way. Our EKF followed the wheels: with the gyro's offset in its state, it put the gyro's extra turn down to offset.
- **Run 02:** drive 4 hit something and isn't listed.
- **Run 03:** recorded on the laptop, whose clock ran 1.5 s ahead of the Pi's; the tool times each command by the `/odom` stamp recorded just before it, so this doesn't matter. Drive 0 was the same square steered from the laptop: one turn stopped 3.2° past its target and our EKF ended 51 mm off, so `odom_drive.py` now runs on the Pi. The robot's near-perfect end was two errors cancelling: our EKF counted 0.75° too much turn per square, and the turns carried on about as far past their targets.
- **Run 04:** also two turns on the spot each way (`spin 720`, `spin -720`). Our EKF counted 0.02% too much turn, robot_localization 0.42% too little and `/odom` 0.74% too little.
- **Run 05:** the day after run 04, before the LiDAR went on, to check the gyro's error no longer changes between days. Two turns on the spot each way came first (drives 0–1). The Pi had been turned and moved to the robot's right side since run 04; the IMU hadn't moved. Two turns on the spot: our EKF 0.027% too much, robot_localization 0.34% and `/odom` 0.65% too little. The right square's turns ran 0.66–1.05° past their targets, against about 0.25° in run 04, and our EKF's turn error was larger there: 0.55°, against 0.32° in the left square. Battery 11.85–11.71 V, against 12.09–11.82 V in run 04.
- **Run 06:** two turns on the spot each way came first; the first `spin 720` (drive 0) was repeated as drive 2, so drive 0 isn't listed. On the spins our EKF counted 0.16% too little turn, robot_localization 0.53% and `/odom` 0.68%. The gyro alone read 0.08% low, against 0.03% and 0.34% high in runs 04 and 05: its scale varies by a few tenths of a percent between days, and our EKF, which sits about a quarter of the way from the gyro towards the wheels, follows it. Replays of runs 04–06 with the wheels' turn scaled up 0.3–0.6%, or the gyro's noise set to its 10 Hz value, did worse overall, so the EKF is unchanged.

What the runs show:

- **`/odom` misses some of every turn.** The body turns further than the wheels count, mostly as it starts and stops, probably from the gearbox's backlash and the tyres' give, since the encoders are on the motor side. The gyro sees it; the wheels can't.
- **The 44 Hz gyro filter let vibration alias.** The gyro is read at 50 Hz, so anything between 25 and 44 Hz, mostly motor vibration, folded into false slow readings, and the gyro's error changed from session to session: our EKF, which mostly follows the gyro, read 1.3° short per square in run 02 and 0.75° over in run 03. With the 10 Hz filter the gyro's spread while driving straight fell from 2.0 × 10⁻² to 1.2 × 10⁻² rad/s (variance 3.9 × 10⁻⁴ to 1.3 × 10⁻⁴, from `tools/odom_imu_noise.py` on runs 03 and 04), and our EKF's error from 0.75° to 0.17° per square. A day later (run 05) two turns on the spot read the same as in run 04, 0.027% against 0.02%, so the gyro's error now holds between days.
- **How far the robot carries on.** By our EKF, with `odom_drive.py` on the Pi, run 03's turns ended 0.89° past their targets (spread 0.18) and its sides 3.1 mm past (spread 1.5), stopping 1.9° and 11 mm short; run 04's turns ended 0.24° past and its sides 0.1 mm short, stopping 2.8° and 14 mm short. The extra 0.24° is the 10 Hz filter's 9 ms delay at 0.5 rad/s, so `odom_drive.py` now stops 3.0° and 14 mm short. In run 05 the turns ended 0.48° past (spread 0.37) and the sides 0.3 mm past. In run 06, with the pose about 40 ms fresher, the turns ended 1.05° short (spread 0.16) and the sides 3.3 mm short (spread 1.6), so `odom_drive.py` now stops 2.0° and 11 mm short.
- **`/odom` now misses 0.65–0.74% of two turns on the spot** (runs 04–06), against 0.2% after the floor calibration on 25 November. It isn't explained yet, and it doesn't affect our EKF.


## Maps ([maps/](maps/))

Maps from SLAM Toolbox (`ros2 launch robot_description slam.launch.py`, with `ros/robot_description/config/slam.yaml`), built on the Pi while driving by teleop at 0.1 m/s and 0.5 rad/s, and saved from the laptop with `ros2 run nav2_map_server map_saver_cli -f <name>`. Each map is a `.pgm` image with its `.yaml` (5 cm cells, and where the image sits in the `map` frame), plus a `.png` that GitHub can show.

Distances in the room were measured with a tape at about the laser's height, 15 cm up, and are approximate rather than exact to the centimetre. On the map, a wall's position is the average column of its occupied cells over the rows listed in the `-tape.csv`, and a distance is the gap between two walls; a box's size is the distance between the centres of its outermost cells.

Uncertainties are one standard deviation. A wall can be anywhere in its 5 cm cell, so its position on the map is uncertain by ±14 mm (5 cm / √12), and a distance between two walls or edges by ±20 mm; ±50 mm at the very worst. The tape readings are taken as ±10 mm, as they were approximate. A difference combines the two: ±22 mm.

| Run | What | Tape against map |
| --- | --- | --- |
| [01](maps/2026-11-27-run01-first-map.png) | First map: one room, driven round once and back to the start | Five distances, 0.15–2.9 m: −36 to +8 mm, 12 mm on average, each ±22 mm |

Run 01's distances ([2026-11-27-run01-first-map-tape.csv](maps/2026-11-27-run01-first-map-tape.csv)):

| Distance | Tape | Map | Difference |
| --- | --- | --- | --- |
| Top part: middle wall to the cabinet's front | 2.901 ± 0.010 m (114.2 in) | 2.894 ± 0.020 m | −7 ± 22 mm |
| Lower part: width at its upper end | 1.235 ± 0.010 m, re-measured (first read as 49.25 in, 1.251 m) | 1.225 ± 0.020 m | −10 ± 22 mm |
| Lower part: width at its lower end | 1.121 ± 0.010 m (44 1/8 in) | 1.129 ± 0.020 m | +8 ± 22 mm |
| Box: length | 0.686 ± 0.010 m (27 in) | 0.650 ± 0.020 m, or more: its far end isn't mapped | −36 ± 22 mm |
| Box: width | 0.149 ± 0.010 m (5 7/8 in) | 0.150 ± 0.020 m | +1 ± 22 mm |

Four of the five differences are well inside their ±22 mm. The fifth, the box's length, is 1.6 times it, and there the map can only say the box is at least that long.

- **Run 01:** 113 × 195 cells (5.65 × 9.75 m). The long strip at the bottom is a hallway, seen through a doorway. The box is the one used to check which way the LiDAR faces, beside where the robot started. Its far end isn't marked as wall, only its two sides reach it, so its length is the least certain distance. The lower part narrows by 11 cm between the two tape lines; the map has it narrowing by 10 cm. The robot was also steered round the room by watching only the map in RViz, passing close to objects.

## Navigation ([nav/](nav/))

Goal runs from `tools/goal_runs.py` ([pi-setup section 13](../docs/pi-setup.md#13-driving-to-goals-with-nav2)): on a saved map, the robot drives the goals in a `goals-<map>.csv` one after another, and each run logs whether it was reached, its time, the path driven (from the map pose, `map → base_link`) against the straight line from where it started, and how far from the goal's position and heading it stopped. Nav2 and our own planner and follower drive the same goals, so their CSVs compare directly.

- [goals-room.csv](nav/goals-room.csv) ([picture](nav/goals-room.png)): five goals spread over the room mapped on 29 November 2026 (`~/maps/room`), ending back on the start mark. On 1 December 2026 goal 2 moved from (−0.60, −2.46, −142°), down the corridor past a ledge the robot isn't built to cross, to (0.70, 1.00, 90°) in the pocket above the start; runs 01–03 used the old goal 2.

| Run | What | Reached | Time | Path / straight lines | Stopped from the goals |
| --- | --- | --- | --- | --- | --- |
| [01](nav/2026-11-30-run01-nav2.csv) | Nav2, room goals, with a person and things in the way | 5 of 5 | 156 s | 20.9 / 16.7 m (+25%) | 3.7–4.5 cm, 2.9–9.1° |
| [02](nav/2026-11-30-run02-ours.csv) | Ours (A* and pure pursuit), room goals, cleared room | 5 of 5 | 123 s | 18.4 / 16.5 m (+11%) | 4.3–6.7 cm, 1.8–4.8° |
| [03](nav/2026-11-30-run03-nav2.csv) | Nav2, room goals, cleared room, straight after run 02 | 5 of 5 | 122 s | 18.5 / 16.6 m (+11%) | 3.7–4.4 cm, 2.1–14.1° |

Run 01's goals, against the same goals in Nav2's loopback simulator on the laptop, on the same map:

| Goal | Time | Path / straight line | Stopped from the goal | Simulator: time, path / straight line |
| --- | --- | --- | --- | --- |
| 1 | 34.6 s | 3.89 / 3.33 m | 3.7 cm, 8.5° | 20.8 s, 3.41 / 3.30 m |
| 2 | 42.9 s | 6.76 / 4.89 m | 4.5 cm, 9.1° | 32.5 s, 5.51 / 4.84 m |
| 3 | 37.3 s | 4.96 / 3.35 m | 4.4 cm, 2.9° | 24.0 s, 3.92 / 3.32 m |
| 4 | 24.5 s | 3.59 / 3.42 m | 4.4 cm, 7.1° | 21.2 s, 3.40 / 3.42 m |
| 5 | 16.8 s | 1.72 / 1.70 m | 4.3 cm, 4.6° | 16.3 s, 1.68 / 1.69 m |

- **Run 01:** Nav2's first run on the robot (`config/nav2.yaml`, 0.2 m/s). Goals 4 and 5 took about as long and drove about as far as in the simulator. Goals 1–3 took 10–14 s longer and drove 0.5–1.2 m further because the room wasn't clear: someone stood in front of the robot during one goal, a ledge lay on the way to goal 2, and something was in the way of goal 3. It went round each, and stopped inside Nav2's 5 cm and 14° every time. For comparisons, Nav2 and our own stack run on the same day, in the same room.

Runs 02 and 03's goals ([chart](nav/2026-11-30-run02-run03-ours-vs-nav2.png)):

| Goal | Ours: time, path / straight line | Nav2: time, path / straight line | Ours stopped from the goal | Nav2 stopped from the goal |
| --- | --- | --- | --- | --- |
| 1 | 20.7 s, 3.46 / 3.32 m | 20.7 s, 3.51 / 3.27 m | 4.4 cm, 3.0° | 3.7 cm, 2.2° |
| 2 | 32.7 s, 5.55 / 4.84 m | 31.5 s, 5.65 / 4.85 m | 4.6 cm, 2.6° | 4.3 cm, 3.7° |
| 3 | 31.2 s, 4.03 / 3.30 m | 29.6 s, 4.05 / 3.33 m | 6.7 cm, 4.8° | 3.7 cm, 2.1° |
| 4 | 22.6 s, 3.64 / 3.40 m | 23.6 s, 3.53 / 3.43 m | 4.3 cm, 1.8° | 3.9 cm, 14.1° |
| 5 | 15.8 s, 1.74 / 1.69 m | 16.5 s, 1.73 / 1.69 m | 4.5 cm, 3.3° | 4.4 cm, 5.6° |

![Runs 02 and 03: time, path driven and heading error at each room goal, ours against Nav2](nav/2026-11-30-run02-run03-ours-vs-nav2.png)

- **Runs 02 and 03:** our stack (`ros2 launch robot_description robot_nav.launch.py`), then Nav2, back to back from the start mark, in the room cleared of what isn't on the map. Within 1% of each other on time (122.9 against 122.0 s) and path driven (18.42 against 18.46 m). Ours stopped nearer the goals' headings, 3.1° off on average against Nav2's 5.5°; Nav2 stopped nearer their positions, 4.0 cm against 4.9 cm. At goal 3, ours read 6.7 cm away once still, past the 5 cm it had arrived within: its map pose moved while it turned on the spot to the goal's heading.
- **Planned paths** ([picture](nav/2026-11-30-sim-plans-ours-vs-nav2.png)): each stack's first plan for each goal, in Nav2's loopback simulator on the same map, each leg starting from the goal before. Ours, A* on the 5 cm grid, runs straight and turns at 45°, 18.63 m in all; Nav2's NavFn is smoother but wavier, 19.30 m.

![Both stacks' planned paths to the room goals in the loopback simulator](nav/2026-11-30-sim-plans-ours-vs-nav2.png)

**Milestone 5, 6–9 December 2026:** the room's goals with things in the way that aren't on the map ([milestone 5](../docs/milestone-5.md)). On 6 December, a box about 50 cm wide, off-centre, 85 cm ahead of the start mark; from 7 December, a globe 45 cm wide in its place and a post about 10 cm wide on the way to goal 1. Tours are named for what was in the way: `box`, `globe` (and the post), and `bumper` for a low object added under the LiDAR's plane. Each tour from 7 December on was recorded on the Pi into `~/bags/` (outside the repo); `tools/standing_drift.py` reads them. Times and paths are given only for tours that reached all five goals; Nav2's paths were also shorter where it gave up. One tour on 7 December isn't kept, as its first goal was lost before the stack was listening.

| Run | Date | What | Reached | Time | Path / straight lines | Stopped from the goals |
| --- | --- | --- | --- | --- | --- | --- |
| [04](nav/2026-12-06-run04-ours-box.csv) | 6 Dec | Ours, 50 cm box on the way to goal 1 | 5 of 5 | 109.7 s | 16.45 / 13.30 m (+24%) | 4.5–5.3 cm, 2.9–6.4° |
| [05](nav/2026-12-06-run05-ours-box-person.csv) | 6 Dec | Ours, box, with a person stepping in its way | 5 of 5 | 128.3 s | 17.73 / 13.25 m (+34%) | 4.5–5.3 cm, 3.5–13.9° |
| [06](nav/2026-12-06-run06-ours-box-bumper.csv) | 6 Dec | Ours, box and a low object; the bumper hit it, and it turned before backing up | 5 of 5 | 114.6 s | 16.77 / 13.21 m (+27%) | 3.8–6.3 cm, 2.6–13.1° |
| [07](nav/2026-12-06-run07-nav2-box.csv) | 6 Dec | Nav2, box; goal 1 failed in the gap beside it | 4 of 5 | – | – | 4.1–4.3 cm, 0.1–7.9° |
| [08](nav/2026-12-06-run08-ours-box-bumper.csv) | 6 Dec | Ours, box and a low object, the back-up fixed | 5 of 5 | 121.1 s | 16.70 / 13.29 m (+26%) | 3.5–7.9 cm, 5.3–10.9° |
| [09](nav/2026-12-06-run09-ours-box-bumper.csv) | 6 Dec | Ours, box and a low object; goal 3 failed after a 25 cm localization jump | 4 of 5 | – | – | 4.2–5.0 cm, 4.1–9.1° |
| [10](nav/2026-12-07-run10-ours-globe-bumper.csv) | 7 Dec | Ours, globe, post and a low object | 5 of 5 | 113.5 s | 17.29 / 13.32 m (+30%) | 4.2–5.3 cm, 2.9–10.9° |
| [11](nav/2026-12-07-run11-ours-globe-bumper.csv) | 7 Dec | Ours, globe, post and a low object; one bumper hit | 5 of 5 | 120.9 s | 17.39 / 13.29 m (+31%) | 4.0–7.2 cm, 3.9–13.7° |
| [12](nav/2026-12-07-run12-ours-globe-bumper.csv) | 7 Dec | Ours, globe, post and a low object; one bumper hit | 5 of 5 | 122.8 s | 17.70 / 13.22 m (+34%) | 4.0–4.9 cm, 2.2–5.0° |
| [13](nav/2026-12-07-run13-ours-globe-bumper.csv) | 7 Dec | Ours, globe, post and a low object; one bumper hit | 5 of 5 | 122.6 s | 17.46 / 13.29 m (+31%) | 4.0–6.4 cm, 2.7–7.0° |
| [14](nav/2026-12-07-run14-ours-globe.csv) | 7 Dec | Ours, globe and post | 5 of 5 | 108.8 s | 16.74 / 13.29 m (+26%) | 4.4–8.6 cm, 3.6–6.7° |
| [15](nav/2026-12-07-run15-ours-globe.csv) | 7 Dec | Ours, globe and post | 5 of 5 | 120.1 s | 17.64 / 13.27 m (+33%) | 4.4–4.9 cm, 4.3–13.7° |
| [16](nav/2026-12-07-run16-ours-globe.csv) | 7 Dec | Ours, globe and post | 5 of 5 | 111.0 s | 17.49 / 13.28 m (+32%) | 3.9–4.5 cm, 2.3–4.5° |
| [17](nav/2026-12-07-run17-nav2-globe.csv) | 7 Dec | Nav2, globe and post; goals 2, 3 and 5 failed, in the gap above the globe | 2 of 5 | – | – | 3.1–4.1 cm, 6.0–8.9° |
| [18](nav/2026-12-07-run18-nav2-globe.csv) | 7 Dec | Nav2, globe and post; goals 2 and 3 failed | 3 of 5 | – | – | 3.8–4.1 cm, 4.3–9.4° |
| [19](nav/2026-12-07-run19-nav2-globe.csv) | 7 Dec | Nav2, globe and post; goals 2 and 3 failed | 3 of 5 | – | – | 3.6–4.1 cm, 6.6–8.7° |
| [20](nav/2026-12-07-run20-ours-globe.csv) | 7 Dec | Ours, arriving within 2 cm and slowing into the heading | 5 of 5 | 118.2 s | 17.41 / 13.38 m (+30%) | 0.9–1.5 cm, 2.9–3.7° |
| [21](nav/2026-12-07-run21-ours-globe.csv) | 7 Dec | Ours, as run 20 | 5 of 5 | 116.8 s | 17.38 / 13.35 m (+30%) | 0.4–2.1 cm, 3.0–3.8° |
| [22](nav/2026-12-07-run22-ours-globe.csv) | 7 Dec | Ours, as run 20 | 5 of 5 | 114.0 s | 17.46 / 13.35 m (+31%) | 1.2–4.4 cm, 0.1–3.8° |
| [23](nav/2026-12-07-run23-ours-globe.csv) | 7 Dec | Ours, allowing for its lag; new localization settings | 5 of 5 | 115.6 s | 17.11 / 13.36 m (+28%) | 1.3–2.0 cm, 0.1–0.9° |
| [24](nav/2026-12-07-run24-ours-globe.csv) | 7 Dec | Ours, as run 23 | 5 of 5 | 118.8 s | 17.30 / 13.37 m (+29%) | 1.1–2.6 cm, 0.0–0.7° |
| [25](nav/2026-12-07-run25-ours-globe.csv) | 7 Dec | Ours, as run 23 | 5 of 5 | 112.9 s | 16.90 / 13.36 m (+26%) | 1.3–2.1 cm, 0.0–0.4° |
| [26](nav/2026-12-07-run26-ours-globe.csv) | 7 Dec | Ours, arriving within 1 cm | 5 of 5 | 110.5 s | 16.35 / 13.38 m (+22%) | 0.3–1.4 cm, 0.2–0.5° |
| [27](nav/2026-12-07-run27-ours-globe.csv) | 7 Dec | Ours, as run 26 | 5 of 5 | 116.1 s | 16.73 / 13.38 m (+25%) | 0.3–2.8 cm, 0.2–0.6° |
| [28](nav/2026-12-07-run28-ours-globe.csv) | 7 Dec | Ours, as run 26 | 5 of 5 | 113.1 s | 16.64 / 13.38 m (+24%) | 0.2–0.7 cm, 0.4–0.5° |
| [29](nav/2026-12-08-run29-ours-globe.csv) | 8 Dec | Ours, our EKF holding a standing robot's position | 5 of 5 | 114.4 s | 17.18 / 13.39 m (+28%) | 0.3–0.5 cm, 0.0–0.4° |
| [30](nav/2026-12-08-run30-ours-globe.csv) | 8 Dec | Ours, as run 29 | 5 of 5 | 111.9 s | 16.72 / 13.37 m (+25%) | 0.4–1.3 cm, 0.1–0.8° |
| [31](nav/2026-12-08-run31-ours-globe.csv) | 8 Dec | Ours, as run 29 | 5 of 5 | 113.5 s | 16.65 / 13.38 m (+24%) | 0.3–0.4 cm, 0.1–0.9° |
| [32](nav/2026-12-09-run32-ours-globe.csv) | 9 Dec | Ours, scans re-stamped, localization matching while still, settling at each goal | 5 of 5 | 119.5 s | 17.25 / 13.39 m (+29%) | 0.2–0.7 cm, 0.3–11.8° |
| [33](nav/2026-12-09-run33-ours-globe.csv) | 9 Dec | Ours, as run 32 | 5 of 5 | 113.5 s | 16.29 / 13.39 m (+22%) | 0.4–1.0 cm, 0.0–1.5° |
| [34](nav/2026-12-09-run34-ours-globe.csv) | 9 Dec | Ours, as run 32 | 5 of 5 | 115.5 s | 17.04 / 13.37 m (+27%) | 0.5–1.1 cm, 0.3–1.6° |
| [35](nav/2026-12-09-run35-ours-globe.csv) | 9 Dec | Ours, braking for each goal from full speed | 5 of 5 | 107.1 s | 16.66 / 13.38 m (+25%) | 1.3–2.0 cm, 0.0–2.0°, before its creep |

- **Going round:** ours reached 139 of 140 goals over its 28 tours; Nav2 12 of 20 over its 4, held up in gaps beside the obstacles that ours went through, where Regulated Pure Pursuit's collision check reported a collision ahead. On goal 1, the one both started from the same place each time, ours took 24.4 s on average on 7 December (runs 10–16) and Nav2 26.7 s (runs 17–19).
- **Ending on the mark:** by hand, from the bumper's tip to the start mark at the end of each tour: about 7–10 cm until run 16, then 4.7–6.7 cm (runs 20–22), 3.6–4.5 cm (23–25), 2.5–3.0 cm (26–28), 3.2 cm (29–31), all of it forward and to the right, 1.5–2.1 cm (32–34), 0–0.5 cm forward and 1.5–2 cm right, and 1.6 cm (35).
- **Scan times:** the LiDAR's scans were stamped about 80 ms before they were taken, so SLAM Toolbox placed each one where the robot had been 80 ms before ([pi-setup section 9](../docs/pi-setup.md#9-the-lidar)). `tools/scan_lag.py`, which lines each scan's heading through a turn up with the EKF's, read 75–85 ms over 32 turns on four tours on 7–8 December, and medians of −5 to +5 ms on 9 December's three, re-stamped. Replaying 8 December's tours through localization offline, matching a scan while standing still moved each end pose 2.0–2.4 cm forward, toward what was measured by hand; on the robot, the forward part went from 2.5–3 cm to 0–0.5 cm.
- **Run 32, goal 1:** 11.8° past the heading. A localization correction brought the goal within reach while the robot turned at full rate toward it, and it stopped commanding the turn there; the ramp's stop carried it on. It now stops only once its turn is slow enough to stop within the heading.
- **Run 35:** braking for each goal, at full speed until about 7 cm out, rather than slowing over the last 40 cm ([milestone 5](../docs/milestone-5.md#changed-after-the-milestone)): 107.1 s against 113.5–119.5 s for runs 32–34. `goal_runs.py` reads each stop once the robot has stood still for 1 s, which is now during the follower's wait before it creeps the last centimetres, so its 1.3–2.0 cm are from before the creep.

## Exploring ([exploration/](exploration/))

The robot exploring the room on its own, from no map ([milestone 6](../docs/milestone-6.md), [pi-setup section 15](../docs/pi-setup.md#15-exploring-a-room)): SLAM Toolbox maps, and our planner drives from frontier to frontier until none is left, then back to the start. The explored map is saved with `map_saver_cli`, compared with `tools/compare_maps.py` against the room's map from 29 November (`~/maps/room`, outside the repo), and drawn on it with `tools/plot_explored.py`. Each run is recorded on the Pi into `~/bags/` (outside the repo). Three more on 9 December aren't kept: one was started again, and one's battery ran low after 92 s.

| Run | Date | What | Time | Path | Goals | Floor mapped | Ended from the start mark, measured by hand |
| --- | --- | --- | --- | --- | --- | --- | --- |
| [01](exploration/2026-12-09-run01-first-room.png) | 9 Dec | The room, with furniture moved and a box put in its way | 399 s | 46.9 m | 28: 14 reached, 4 left as their frontiers went, 10 dropped | 97.0% | 1.5 cm |
| [02](exploration/2026-12-09-run02-first-room.png) | 9 Dec | As run 01, with bumper hits kept as walls | 260 s to `No frontier left` | 29.7 m | 24: 16 reached, 8 left, none dropped | 97.0% | Didn't get back: no path it would plan from beside the couch |
| [03](exploration/2026-12-09-run03-first-room.png) | 9 Dec | As run 02, keeping 15.7 cm from walls rather than 18.2, backing up 20 cm by odometry, and a box put on its path | 263 s | 29.4 m | 27: 13 reached, 12 left, 2 dropped | 97.2% | 0.2 cm |
| [04](exploration/2026-12-09-run04-second-room.png) | 9 Dec | A second room it had never been in, about 11 by 12 m, with people walking about | 677 s | 94.2 m | 52: 34 reached, 17 left, 1 dropped | 51 m²; no earlier map to compare | 1 cm |
| [05](exploration/2026-12-10-run05-first-room.png) | 10 Dec | The first room, leaving what it can't reach, at up to 0.4 m/s rather than 0.2 | 88 s | 16.0 m | 14, none dropped | 92.1% | Exactly on it |
| [06](exploration/2026-12-10-run06-first-room.png) | 10 Dec | As run 05 | 85 s | 16.7 m | 10, none dropped | 96.1% | Exactly on it |
| [07](exploration/2026-12-10-run07-first-room.png) | 10 Dec | As run 05, turning on the spot at up to 1.5 rad/s rather than 1, and at full speed with 15 cm of room rather than 20 | 75 s | 16.0 m | 16, none dropped | 97.4% | Exactly on it |
| [08](exploration/2026-12-10-run08-second-room.png) | 10 Dec | As run 07, in run 04's room | 156 s | 33.5 m | 26, 1 dropped | All 35.6 m² it could reach | 1 cm behind and 1 cm left |

[Milestone 6](../docs/milestone-6.md#tested-on-the-robot) describes the runs. What else is worth knowing about the data:

- **Fits:** how far each explored map had to be moved to fit the earlier one, and how far its walls then lay from it. In the first room, the walls that didn't move lie within a cell or two of the earlier map; the distances mostly measure the furniture moved since.

  | Run | Fitted by | Walls from the earlier map's |
  | --- | --- | --- |
  | 01 | 0.8 and 0.2 cm, 1.67° | median 6.5 cm, 95% within 56.4 cm |
  | 02 | 3.4 and 1.0 cm, 5.55° | – |
  | 03 | 1.2 and 1.1 cm, 1.62° | median 5.7 cm, 95% within 52.5 cm |
  | 05 | 1.1 and 0.5 cm, 1.65° | median 6.4 cm, 95% within 52.8 cm |
  | 06 | 7.3 and 28.0 cm, 3.22° | median 6.4 cm, 95% within 54.3 cm |
  | 07 | 0.1 and 1.2 cm, 1.05° | median 6.4 cm, 95% within 62.0 cm |
  | 08, onto 04's | 0.1 and 1.0 cm, 1.00° | median 2.3 cm, 95% within 14.6 cm |

- **Run 06** fits 28 cm off probably because the robot's nodes weren't restarted after run 05, so its map began where run 05's odometry had got to.
- **Floor mapped on 10 December:** runs 05 and 06 had less to map, as walls had gone up across the room's lower part and most of the hallway. Run 08 mapped 90.1% of run 04's floor, but that counts floor seen through windows.
- **Where the maps come from:** `map_saver_cli`, except runs 03, 04 and 05's, which are the last `/map` in the run's recording. For run 02, the two match pixel for pixel.

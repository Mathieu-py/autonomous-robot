# Bench tests

Each part was tested on its own before anything was soldered. All of them passed.

| Test | Date | Result |
| --- | --- | --- |
| [Batteries](#batteries) | 5 November 2026 | 3.82 / 3.83 / 3.83 V; no damage |
| [1. Pi power](#1-pi-power) | 6 November | Lowest 5.16 V, `throttled=0x0`, peak 54.9 °C |
| [2. LiDAR](#2-lidar) | 5 November | Health OK, 10 Hz, live scan in RViz |
| [3. Encoders at 3.3 V](#3-encoders-at-33-v) | 5 November | Both work at 3.3 V; no 5 V divider needed |
| [4. Spin and stall current](#4-spin-and-stall-current) | 6 November | Stall about 2.4–3.2 A; free spin about 0.15 A |
| [5. Odometry constants](#5-odometry-constants) | 6 November | About 68 mm wheels; about 2473 ticks per turn |
| [6. Bumper and low-battery cutoff](#6-bumper-and-low-battery-cutoff) | 9 November | Bumpers, low battery and stall all stop the motors |
| [7. MPU-6050](#7-mpu-6050) | 6 November | Found at `0x68`; Z about 15,470 flat |

## Batteries

**Check:** inspect each pack for puffing, dents, tears or a chemical smell, and read its cells with a voltage alarm on the balance plug.

**Pass:** each cell reads 3.7–3.9 V, all three within about 0.05 V of each other.

**Result:** both packs read 11.5 V (3.82, 3.83 and 3.83 V), with no puffing, damage or smell.

Charge the packs inside the LiPo bag, on a hard surface, and stay nearby.

## 1. Pi power

### Set up the Pi

1. In [Raspberry Pi Imager](https://www.raspberrypi.com/software/), choose Raspberry Pi 5, then Other general-purpose OS → Ubuntu → **Ubuntu Server 24.04.x LTS (64-bit)**. Don't use 26.04, which ROS 2 Jazzy doesn't support.
2. In the customisation step, set the hostname (`robot-pi`), username, password, WiFi and SSH with password login.
3. With the Pi unplugged, fit the active cooler, plug its cable into `FAN`, and insert the card.
4. Boot, wait 3–5 minutes, find the Pi's address in the router's list of connected devices, and connect:
   ```
   ssh <username>@<the Pi's address>
   ```
5. Check that this shows Ubuntu 24.04.x and `aarch64`:
   ```bash
   lsb_release -d && uname -m
   ```
6. Update the system:
   ```bash
   sudo apt update && sudo apt full-upgrade -y
   ```
7. Add `usb_max_current_enable=1` to `/boot/firmware/config.txt`, then reboot.

### Load test the converter

**Check:** with the converter on a 12 V bench supply and powering the Pi, load the processor (`stress-ng --cpu 4 --timeout 120s`) while reading `vcgencmd get_throttled` and `vcgencmd pmic_read_adc EXT5V_V`.

**Pass:** `throttled=0x0` throughout, and at least 4.8 V.

**Result:** `throttled=0x0` throughout, 5.16–5.22 V, and 54.9 °C at most. No USB devices were attached.

## 2. LiDAR

**Check:** on the laptop, with the USB adapter passed into WSL by [usbipd-win](https://github.com/dorssel/usbipd-win), run `ros2 launch sllidar_ros2 view_sllidar_c1_launch.py`.

**Pass:** the driver reports health OK, and the scan in RViz shows the room and reacts to a hand.

**Result:** health OK, Standard scan mode at 10 Hz, firmware 1.02.

## 3. Encoders at 3.3 V

**Check:** power an encoder from the Pico's 3.3 V pin, and count its edges while turning the wheel by hand.

**Pass:** the count goes up one way and down the other, by about 2464 a turn.

**Result:** both passed, with the Pico's internal pull-ups on. The first counted 2334 on one turn judged by eye, and skipped none; the second's count wasn't recorded.

## 4. Spin and stall current

**Check:** let each motor spin at 12 V. Then, at 3 V, hold its wheel still for under 2 seconds and multiply the current by 4.

**Pass:** it spins smoothly, and the calculated stall current is 5 A or less, the MDD3A's peak.

**Result:** for both motors, about 0.15 A spinning and 0.6–0.8 A held at 3 V, so about 2.4–3.2 A stalled at 12 V. That can exceed the MDD3A's 3 A continuous rating, so the firmware doesn't leave a motor stalled.

## 5. Odometry constants

**Check:** measure the wheels with calipers, and count encoder ticks over 10 marked turns. The expected count is 2464 a turn: 11 pulses × 4 edges × 56:1.

**Result:** both wheels are about 68 mm across. The first counted 24,734 ticks over 10 turns, or about 2473 a turn, with none skipped; the second about the same. Driving on the floor later gave 67.0 mm as the wheels roll ([odometry calibration](../results/README.md#odometry-calibration-odometry)).

## 6. Bumper and low-battery cutoff

**Check:** with the wheels lifted and spinning, press each bumper switch, then lower the supply past 10.5 V.

**Pass:** the motors stop both times.

**Result, 9 November** ([logs](../results/README.md#safety-checks-safety)):

- **Bumpers:** every press stopped both motors at once, and they restarted only after the next commanded stop.
- **Low battery:** the wheels stopped as the filtered reading crossed 10.5 V, and it cleared once the supply was back above 11.0 V.
- **Stall:** holding a wheel sagged the supply, limited to 1.5 A, so the low-battery cutoff acted first. Unplugging an encoder's ground did trigger the stall check.

**Re-run on 23 November,** after a firmware review, with the Pi on the same supply: the bumper, low-battery and over-limit turn checks passed, and with the motor switch off the stall check stopped the first motor each time. The second motor's wasn't confirmed, as holding its wheel sagged the supply until the Pi lost power.

The stall check now stops a driven wheel whose power is 0.5 or more away from what its speed needs for 0.5 s, which catches a held, jammed or backwards-encoder wheel. Until 27 November it caught only a wheel turning under 0.05 rev/s.

## 7. MPU-6050

**Check:** scan the Pico's I2C bus, then read the acceleration with the board lying flat.

**Pass:** it's found at `0x68`, and Z reads about 16,384 (1 g), with X and Y much smaller.

**Result:** found at `0x68`, reading about X 1250, Y 150 and Z 15,470, or 0.94 g. The EKF doesn't use the accelerometer, so its offsets aren't calibrated; the gyro's is measured at start-up.

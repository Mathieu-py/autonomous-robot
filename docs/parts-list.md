# Parts list

The robot's parts cost about CAD $710, and the soldering iron and multimeter another $61, before tax and shipping. Prices are from October and November 2026.

The parts follow the [linorobot2](https://github.com/linorobot/linorobot2) reference design, so its firmware could stand in if the custom firmware stalled. Within that, they're the cheapest with encoders and an IMU good enough for odometry.

## Parts

### Computing and sensing

| Part | Price | Used for |
| --- | --- | --- |
| [Raspberry Pi 5, 4 GB](https://www.canakit.com/raspberry-pi-5-4gb.html) | 154.95 | Onboard computer: Ubuntu 24.04, ROS 2 Jazzy, SLAM, navigation |
| [Raspberry Pi 5 Active Cooler](https://www.canakit.com/raspberry-pi-5-active-cooler.html) | 6.95 | Keeps the Pi from slowing down under SLAM's load |
| [SanDisk Extreme Pro 32 GB microSD (A1)](https://www.pishop.ca/product/sandisk-extreme-pro-microsdxc-card-32-gb-class-10-blank/) | 29.95 | Pi operating system |
| [Micro-HDMI to HDMI cable](https://www.pishop.ca/product/micro-hdmi-to-hdmi-cable-for-pi-4-3ft-black/) | 5.95 | A screen, if the Pi doesn't come up on WiFi |
| [RPLIDAR C1 (Waveshare)](https://www.amazon.ca/dp/B0CT31PH8S) | 93.99 | 2D LiDAR: time-of-flight, 12 m range, 10 Hz |
| [Raspberry Pi Pico 2 WH](https://www.pishop.ca/product/raspberry-pi-pico-2w-with-header/) | 11.95 | Motor microcontroller: encoders, speed control, safety stops |
| [USB-A to micro-USB cable](https://www.pishop.ca/product/usb-cable-a-to-micro-b-45cm-black/) | 2.95 | Connects the Pi to the Pico |
| [Adafruit MPU-6050](https://www.pishop.ca/product/adafruit-mpu-6050-6-dof-accel-and-gyro-sensor-stemma-qt-qwiic/) | 18.85 | IMU for the EKF |

### Motors and chassis

| Part | Price | Used for |
| --- | --- | --- |
| [JGB37-520 encoder motor set, 178 RPM](https://www.amazon.ca/dp/B0H4RH7MRN), two | 38.66 | Drive motors: 12 V, 56:1 gearbox, with wheels, brackets and couplings |
| [Cytron MDD3A dual motor driver](https://www.digikey.ca/en/products/result?keywords=1597-105090004-ND) | 15.81 | 4–16 V; 3 A continuous and 5 A peak per channel; 3.3 V logic |
| [KangTeer ball transfer units](https://www.amazon.ca/dp/B072M9S2CQ) | 11.89 | Caster. The small ball suits hard floors and low carpet. |
| [HiLetgo KW12-3 microswitches](https://www.amazon.ca/dp/B07X142VGC) | 20.00 | Front bumper |
| [Nylon standoff kit, M2 / M2.5 / M3](https://www.amazon.ca/dp/B07WSCZ2KH) | 12.99 | Mounting the boards |
| 3D-printed decks and mounts | about 10 | Chassis |

### Power

| Part | Price | Used for |
| --- | --- | --- |
| [Zeee 3S 2200 mAh LiPo, XT60, 2-pack](https://www.amazon.ca/dp/B0D5LKXHBK) | 42.29 | Main battery, and a spare |
| [Klnuoxj 12/24 V to 5 V 5 A USB-C converter](https://www.amazon.ca/dp/B0CRVW7N2J) | 27.78 | Powers the Pi; 8–32 V input |
| [Inline blade-fuse holders](https://www.amazon.ca/dp/B0D47LJHTW) and [fuses](https://www.amazon.ca/dp/B09H1ZN75M) | 17.98 | 10 A main fuse at the battery |
| [DaierTek mini rocker switches](https://www.amazon.ca/dp/B07S2QJKTX) | 11.99 | Motor-power cutoff; 20 A at 12 V DC |
| [XT60 connectors](https://www.amazon.ca/dp/B07233RVL6) | 10.99 | Battery connector on the robot side |
| [HTRC 2–3S balance charger](https://www.amazon.ca/dp/B0H4PLBZ84) | 23.99 | Charging |
| [LiPo safe bags](https://www.amazon.ca/dp/B0F6LP63HD) | 15.50 | Charging and storing the batteries |
| [LiPo low-voltage alarms](https://www.amazon.ca/dp/B073WXVRBT) | 12.96 | Backup to the firmware's low-battery stop |

### Wiring

| Part | Price | Used for |
| --- | --- | --- |
| [18 AWG silicone wire](https://www.amazon.ca/dp/B01AQOI36M) | 13.44 | Battery, fuse, switch, converter and motor driver |
| [22 AWG silicone wire](https://www.amazon.ca/dp/B089CQHRDT) | 20.49 | Signals |
| [ELEGOO perfboard kit](https://www.amazon.ca/dp/B072Z7Y19F) | 17.99 | The Pico's board |
| [Resistor kit, 1/4 W 1%](https://www.amazon.ca/dp/B07L83JC2J) | 21.99 | Battery divider and I2C pull-ups |
| [470 µF 25 V capacitors](https://www.amazon.ca/dp/B07HDG93HZ) | 14.99 | Motor and logic supply lines |
| [AMS1117-3.3 modules](https://www.amazon.ca/dp/B07NY8PN84) | 11.13 | Encoder power |
| [Screw terminals, 5.08 mm](https://www.amazon.ca/dp/B0CP48D44S) | 11.71 | Motor and power connections |

### Tools

| Part | Price |
| --- | --- |
| [Plusivo 60 W soldering iron kit](https://www.amazon.ca/dp/B07S61WT16) | 36.30 |
| [AstroAI 132A multimeter](https://www.amazon.ca/dp/B07FDBW1PT) | 24.29 |

A bench power supply and calipers were borrowed for the [bench tests](bench-tests.md).

## Compatibility checks

| Check | Parts | Result |
| --- | --- | --- |
| Motor voltage vs battery | 12 V motors, 3S LiPo (11.1 V nominal, 12.6 V full) | OK. A full charge is 5% over the motor rating, so the firmware caps the PWM duty at 95%. |
| Driver voltage | MDD3A (16 V max) vs 12.6 V | OK |
| Driver current vs motor stall | MDD3A 3 A continuous, 5 A peak | OK for short stalls. [Bench test 4](bench-tests.md#4-spin-and-stall-current) estimated 2.4–3.2 A, so the firmware doesn't leave a motor stalled. |
| Driver inputs | MDD3A datasheet | OK. Two PWM inputs per motor: A high and B low runs forward, A low and B high runs backward, both low or both high brakes. Logic high is anything from 1.7 V. |
| Encoder signals vs 3.3 V logic | Encoder supply voltage not stated on the listing; Pico pins take 3.3 V only | OK. [Bench test 3](bench-tests.md#3-encoders-at-33-v) confirmed they work at 3.3 V, so no divider is needed. |
| Pi 5 supply | Klnuoxj 5 V 5 A converter; RPLIDAR C1 draws 230 mA running and **800 mA at startup** | OK with `usb_max_current_enable=1` in `/boot/firmware/config.txt`. The converter doesn't negotiate USB-PD, so without it the Pi limits its USB ports to 600 mA. [Bench test 1](bench-tests.md#1-pi-power) found no undervoltage. |
| Mounting | Pi 5: M2.5 holes<br>RPLIDAR C1: M2.5 threaded holes, screws no deeper than 4 mm<br>MDD3A: 3 mm holes<br>Pico 2 W and MPU-6050: 2.1–2.5 mm holes | The nylon M2/M2.5/M3 kit covers all of them: M2 for the Pico and MPU-6050, M2.5 for the Pi and LiDAR, M2.5 or M3 for the MDD3A. |

## Wiring overview

```
3S LiPo ── 10 A fuse ──┬── 5 V 5 A converter ── USB-C ── Pi 5 ──USB── Pico 2 W
                       │                                   └──USB── RPLIDAR C1
                       └── rocker switch ── MDD3A ──┬── left motor
                                                    └── right motor
```

- **Motor connector:** each motor has a 6-pin connector labelled **M1, GND, C1, C2, VCC, M2**. M1 and M2 go to the MDD3A's motor output. C1 and C2 are the encoder A/B signals. VCC and GND power the encoder.
- **Pico to MDD3A:** two PWM pins per motor.
- **Encoders:** C1/C2 go to the Pico on consecutive GPIO pairs, with the Pico's internal pull-ups on.
- **Encoder power:** a separate AMS1117-3.3 module, fed from the Pico's VBUS pin (5 V from the Pi's USB), not the Pico's own 3V3 pin.
- **IMU:** MPU-6050 on the Pico's I2C (GP4/GP5), address 0x68, with 2 kΩ pull-ups to 3.3 V as linorobot2 requires.
- **Battery sensing:** a 33k/10k divider from the battery to GP28, which keeps the pin below 3.3 V.
- **Grounds and capacitors:** one common ground for everything, and 220–470 µF capacitors across the motor and logic supply lines.
- **Rocker switch:** cuts motor power only, so the Pi and Pico stay up. It's on the top deck, within reach without passing the wheels.
- **Bumper:** two microswitches on Pico GPIO pins, each wired with its normally-open contact to ground and the Pico's internal pull-up on. The firmware stops the motors whenever one is pressed, whatever the Pi is commanding, with one exception: while the bumper is the only thing wrong, it lets the Pi back the robot slowly away (both wheels backward, or one still, at up to 0.5 rev/s). Forward and turning on the spot stay refused until the bumper is released and a stop is commanded.
- **Low-battery cutoff:** the Pico stops the motors at 10.5 V (3.5 V per cell) and asks the Pi to shut down at 10.2 V (3.4 V). Otherwise the converter would keep the Pi running down to 8 V (about 2.7 V per cell), which damages a LiPo. A beeping alarm is the backup.
- **MDD3A's 5 V output:** it gives only 200 mA, so it doesn't power the Pi or the LiDAR.

## Considered and rejected

| Part | Reason |
| --- | --- |
| L298N driver | Old bipolar design that drops 2–5 V as heat, so the motors see 8–10 V |
| DRV8833 driver | 10.8 V maximum, below a fully charged 3S pack |
| TT-motor chassis kits | Slotted-disc encoders are too coarse for odometry |
| Xiaomi LDS-02 LiDAR | No ROS 2 driver |
| LSM6DSOX or ICM-20948 IMU | Not supported by linorobot2's firmware, the fallback |
| microSD cards without an A1 or A2 rating | Slow random access makes the Pi sluggish |
| Pi 5 2 GB | Saves $45, but compiling C++ ROS packages on it runs out of memory |
| Pi 5 8 GB | $90 more |

## Sources

- [linorobot2_hardware](https://github.com/linorobot/linorobot2_hardware), jazzy branch, and its [wiki](https://github.com/linorobot/linorobot2_hardware/wiki): supported boards, IMUs, motor drivers, wiring rules
- [RPLIDAR C1 datasheet](https://files.waveshare.com/wiki/RPLIDAR-C1/SLAMTEC_rplidar_datasheet_C1_v1.0_en.pdf): power, startup current, mounting
- [Cytron MDD3A datasheet](https://cdn.shopify.com/s/files/1/0176/3274/files/MDD3A_Datasheet.pdf): inputs, logic levels, mounting
- [Raspberry Pi 5 mechanical drawing](https://pip-assets.raspberrypi.com/categories/892-raspberry-pi-5/documents/RP-008347-DS-1-raspberry-pi-5-mechanical-drawing.pdf) and [Pico 2 W datasheet](https://pip-assets.raspberrypi.com/categories/1088-raspberry-pi-pico-2-w/documents/RP-008304-DS-2-pico-2-w-datasheet.pdf): mounting holes
- [Raspberry Pi power supply documentation](https://github.com/raspberrypi/documentation/blob/master/documentation/asciidoc/computers/raspberry-pi/power-supplies.adoc): the 600 mA USB limit and `usb_max_current_enable`

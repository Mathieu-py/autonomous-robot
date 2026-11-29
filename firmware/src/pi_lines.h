#pragma once

#include <array>

#include "devices/imu_reading.h"
#include "drive/drivetrain.h"

// A line for the Pi, without the newline; ros/pico_bridge parses it.
using PiLine = std::array<char, 128>;

// The lines' format version: bump it with any change, in the bridge too.
constexpr int kProtocolVersion = 1;

// "FIRMWARE: protocol <version>, build <git describe>", once a second.
PiLine format_firmware_line(const char* build);

// "S,<first_count>,<second_count>,<first_rps>,<second_rps>,<volts>,<stop>"
PiLine format_status_line(const PeriodReport& report);

// "I,<ax>,<ay>,<az>,<gx>,<gy>,<gz>" in m/s^2 and rad/s, chip axes.
PiLine format_imu_line(const ImuReading& reading);

// Asks the Pi to power off; repeated while the battery is critically low.
// Never change it: a bridge on another protocol version still acts on it.
constexpr char kShutdownLine[] = "SHUTDOWN: battery critically low";

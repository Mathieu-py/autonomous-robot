#pragma once

// Values that more than one node uses.
namespace robot_nav {

inline constexpr double kControlPeriodS = 0.05;
// Older than this, localization, the EKF or the LiDAR has stopped.
inline constexpr double kMaxDataAgeS = 0.5;

// The Pico's stop reasons, as the firmware names them.
inline constexpr char kNoStopReason[] = "none";
inline constexpr char kBumperStopReason[] = "bumper";
inline constexpr char kLowBatteryStopReason[] = "low battery";

}  // namespace robot_nav

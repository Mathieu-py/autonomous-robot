#pragma once

// Checked by both the firmware's tests and the bridge's.
inline constexpr char kExampleCommandLine[] = "V 0.500 -0.250";
inline constexpr char kExampleStatusLine[] =
    "S,100,-200,0.500,-0.250,11.93,none";
inline constexpr char kExampleImuLine[] =
    "I,0.4300,-0.1300,9.2700,-0.02950,0.00010,0.05236";
inline constexpr char kExampleShutdownLine[] =
    "SHUTDOWN: battery critically low";
inline constexpr char kExampleFirmwareLine[] =
    "FIRMWARE: protocol 1, build 007fd7c";

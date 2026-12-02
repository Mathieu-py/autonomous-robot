cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2_w CACHE STRING "Board type")

if(NOT DEFINED ENV{PICO_SDK_PATH})
  message(FATAL_ERROR "Set PICO_SDK_PATH to your pico-sdk folder")
endif()
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
# Built and run on 2.3.1; the stdout timeout and pico2_w rely on recent SDKs.
if(PICO_SDK_VERSION_STRING VERSION_LESS "2.3.1")
  message(FATAL_ERROR "Needs pico-sdk 2.3.1 or newer, found ${PICO_SDK_VERSION_STRING}")
endif()

project(robot_firmware C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 20)

pico_sdk_init()

set(FIRMWARE_SOURCES
  src/main.cpp
  src/pi_lines.cpp
  src/bench/imu_test.cpp
  src/bench/mode.cpp
  src/bench/motor_tests.cpp
  src/bench/phase_sequence.cpp
  src/devices/encoder.cpp
  src/devices/imu.cpp
  src/devices/imu_reading.cpp
  src/devices/motor.cpp
  src/devices/pwm_levels.cpp
  src/drive/drive_command.cpp
  src/drive/drivetrain.cpp
  src/drive/safety.cpp
  src/drive/speed_controller.cpp
  src/drive/wheel.cpp
)
add_executable(robot_firmware ${FIRMWARE_SOURCES})
# Warnings on our sources only: the SDK compiles its own into this target too.
set_source_files_properties(${FIRMWARE_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wall;-Wextra;-Werror")
target_include_directories(robot_firmware PRIVATE src)

# Encoder counting program from Raspberry Pi's pico-examples (BSD-3-Clause).
pico_generate_pio_header(robot_firmware ${CMAKE_CURRENT_LIST_DIR}/src/devices/quadrature_encoder.pio)

# The Pico 2 W's LED is wired through its wireless chip, hence cyw43.
target_link_libraries(robot_firmware pico_stdlib hardware_adc hardware_i2c hardware_pio
  hardware_pwm hardware_watchdog pico_cyw43_arch_none)

# Ticks per wheel turn and the wheel limits, from the one copy shared with ROS;
# edits re-run CMake.
set(ROBOT_YAML ${CMAKE_CURRENT_LIST_DIR}/../ros/robot_description/config/robot.yaml)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${ROBOT_YAML})
function(read_robot_yaml key out)
  file(STRINGS ${ROBOT_YAML} line REGEX "^ *${key}:")
  # The number after the colon, not one in the key's name.
  if(NOT line MATCHES ":[ ]*([0-9]+(\\.[0-9]+)?)")
    message(FATAL_ERROR "No ${key} in ${ROBOT_YAML}")
  endif()
  set(${out} ${CMAKE_MATCH_1} PARENT_SCOPE)
endfunction()
read_robot_yaml(ticks_per_rev TICKS_PER_REV)
read_robot_yaml(max_wheel_rps MAX_WHEEL_RPS)
read_robot_yaml(max_wheel_accel_rps2 MAX_WHEEL_ACCEL_RPS2)

# The motor mapping, as the bridge reads it: which way is forward for each
# motor, so a pressed bumper only lets the Pi back the robot away.
function(read_robot_yaml_word key out)
  file(STRINGS ${ROBOT_YAML} line REGEX "^ *${key}:")
  if(NOT line MATCHES ":[ ]*([a-z]+)")
    message(FATAL_ERROR "No ${key} in ${ROBOT_YAML}")
  endif()
  set(${out} ${CMAKE_MATCH_1} PARENT_SCOPE)
endfunction()
read_robot_yaml_word(left_motor LEFT_MOTOR)
read_robot_yaml_word(left_reversed LEFT_REVERSED)
read_robot_yaml_word(right_reversed RIGHT_REVERSED)
if(LEFT_MOTOR STREQUAL "first")
  set(FIRST_MOTOR_REVERSED ${LEFT_REVERSED})
  set(SECOND_MOTOR_REVERSED ${RIGHT_REVERSED})
elseif(LEFT_MOTOR STREQUAL "second")
  set(FIRST_MOTOR_REVERSED ${RIGHT_REVERSED})
  set(SECOND_MOTOR_REVERSED ${LEFT_REVERSED})
else()
  message(FATAL_ERROR "left_motor in ${ROBOT_YAML} is first or second, not ${LEFT_MOTOR}")
endif()
if(NOT "${LEFT_REVERSED};${RIGHT_REVERSED}" MATCHES "^(true|false);(true|false)$")
  message(FATAL_ERROR "left_reversed and right_reversed in ${ROBOT_YAML} are true or false")
endif()

target_compile_definitions(robot_firmware PRIVATE
  ROBOT_TICKS_PER_REV=${TICKS_PER_REV}
  ROBOT_MAX_WHEEL_RPS=${MAX_WHEEL_RPS}
  ROBOT_MAX_WHEEL_ACCEL_RPS2=${MAX_WHEEL_ACCEL_RPS2}
  ROBOT_FIRST_MOTOR_REVERSED=${FIRST_MOTOR_REVERSED}
  ROBOT_SECOND_MOTOR_REVERSED=${SECOND_MOTOR_REVERSED})

# The build the firmware announces: the git commit, as of the last CMake run,
# "-dirty" with uncommitted changes. A commit or git add re-runs CMake.
set(GIT_INDEX ${CMAKE_CURRENT_LIST_DIR}/../.git/index)
if(EXISTS ${GIT_INDEX})
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${GIT_INDEX})
endif()
execute_process(COMMAND git describe --always --dirty
  WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
  OUTPUT_VARIABLE FIRMWARE_BUILD OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(NOT FIRMWARE_BUILD)
  set(FIRMWARE_BUILD unknown)
endif()
# On main.cpp alone, so a new build string doesn't recompile the SDK.
set_property(SOURCE src/main.cpp APPEND PROPERTY COMPILE_DEFINITIONS
  FIRMWARE_BUILD="${FIRMWARE_BUILD}")

# Drop unread serial output instead of blocking the loop (and the watchdog).
target_compile_definitions(robot_firmware PRIVATE PICO_STDIO_USB_STDOUT_TIMEOUT_US=0)
# Room for a period's lines (up to ~160 bytes); what doesn't fit is dropped.
target_compile_definitions(robot_firmware PRIVATE CFG_TUD_CDC_TX_BUFSIZE=256)

pico_enable_stdio_usb(robot_firmware 1)
pico_enable_stdio_uart(robot_firmware 0)

pico_add_extra_outputs(robot_firmware)

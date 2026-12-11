#include <cstdio>
#include <optional>

#include "bench/mode.h"
#include "bench/motor_tests.h"
#include "devices/encoder.h"
#include "devices/imu.h"
#include "devices/motor.h"
#include "drive/drive_command.h"
#include "drive/drivetrain.h"
#include "drive/wheel.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include "hardware/watchdog.h"
#include "periodic_timer.h"
#include "pi_protocol.h"
#include "pico/cyw43_arch.h"
#include "pico/stdio_usb.h"
#include "pico/stdlib.h"
#include "robot_config.h"

namespace {

constexpr Mode kMode = Mode::kDrive;

constexpr uint32_t kControlPeriodMs = 20;
constexpr uint32_t kWatchdogTimeoutMs = 100;
constexpr int64_t kCommandTimeoutMs = 250;
constexpr uint32_t kLedIntervalMs = 500;
constexpr uint32_t kFirmwareLineIntervalMs = 1000;

[[noreturn]] void halt(const char* reason) {
  while (true) {
    printf("ERROR: %s\n", reason);
    sleep_ms(1000);
  }
}

void start_wireless_chip() {
  if (cyw43_arch_init() != 0) {
    halt("failed to start the wireless chip, which drives the LED");
  }
  // The first write takes ~0.5 s, too long for the watchdog.
  cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, false);
}

void toggle_led(bool& is_led_on) {
  is_led_on = !is_led_on;
  cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, is_led_on);
}

void setup_bumper(uint pin) {
  gpio_init(pin);
  gpio_set_dir(pin, GPIO_IN);
  gpio_pull_up(pin);
}

void setup_battery_adc() {
  adc_init();
  adc_gpio_init(kBatteryPin);
  adc_select_input(kBatteryAdcInput);
}

Readings read_hardware(const Encoder& first, const Encoder& second) {
  return {
      .first_count = first.count(),
      .second_count = second.count(),
      // Pressed switches read low.
      .is_bumper_pressed =
          !gpio_get(kFirstBumperPin) || !gpio_get(kSecondBumperPin),
      .battery_volts = static_cast<float>(adc_read()) * kBatteryVoltsPerCount,
  };
}

void read_commands(DriveCommandReader& reader, LatestCommand& latest,
                   int64_t now_ms) {
  int c;
  while ((c = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
    if (const auto command = reader.feed(static_cast<char>(c))) {
      latest.record(*command, now_ms);
    }
  }
}

void stop_test_on_input(MotorTest& test) {
  while (getchar_timeout_us(0) != PICO_ERROR_TIMEOUT) {
    test.stop_on_input();
  }
}

Target speed_target(const std::optional<DriveCommand>& command) {
  if (!command) {
    return {.is_open_loop_power = false,
            .first = 0.0f,
            .second = 0.0f,
            .is_commanded = false};
  }
  return {.is_open_loop_power = false,
          .first = command->first_rps,
          .second = command->second_rps};
}

void print_firmware_line() {
  printf("%s\n", format_firmware_line(FIRMWARE_BUILD).data());
}

void print_connection_notes(bool was_rebooted_by_watchdog,
                            const char* imu_error) {
  print_firmware_line();
  if (was_rebooted_by_watchdog) {
    printf("Rebooted by the watchdog: the firmware had hung\n");
  }
  // The robot drives without the IMU.
  if (imu_error) {
    printf("WARNING: %s\n", imu_error);
  }
}

void print_for_pi(const PeriodReport& report,
                  const std::optional<ImuReading>& imu_reading) {
  printf("%s\n", format_status_line(report).data());
  if (imu_reading) {
    printf("%s\n", format_imu_line(*imu_reading).data());
  }
}

}  // namespace

int main() {
  stdio_init_all();

  // First, so the motor pins stay low during startup.
  const Motor first_motor(kFirstMotorPinA);
  const Motor second_motor(kSecondMotorPinA);

  setup_bumper(kFirstBumperPin);
  setup_bumper(kSecondBumperPin);
  setup_battery_adc();

  // Before the encoders: the wireless chip also claims a PIO state machine.
  start_wireless_chip();

  Encoder first_encoder;
  Encoder second_encoder;
  if (const char* error =
          Encoder::start_pair(kFirstEncoderPinA, kSecondEncoderPinA,
                              first_encoder, second_encoder)) {
    halt(error);
  }

  Imu imu;
  const char* imu_error = imu.start(i2c0, kImuSdaPin, kImuSclPin);
  const bool has_imu = imu_error == nullptr;

  // Last: a hang now reboots the Pico, motors stopped.
  const bool was_rebooted_by_watchdog = watchdog_caused_reboot();
  watchdog_enable(kWatchdogTimeoutMs, true);

  Drivetrain drivetrain(Wheel(kFirstWheelConfig, first_encoder.count()),
                        Wheel(kSecondWheelConfig, second_encoder.count()),
                        kForwardSigns);
  DriveCommandReader command_reader(kMaxWheelRps);
  LatestCommand latest_command(kCommandTimeoutMs);
  bool has_serial_connected = false;

  const absolute_time_t loop_start = get_absolute_time();
  PeriodicTimer control_timer(to_us_since_boot(loop_start), kControlPeriodMs);
  PeriodicTimer led_timer(to_us_since_boot(loop_start), kLedIntervalMs);
  PeriodicTimer firmware_line_timer(to_us_since_boot(loop_start),
                                    kFirmwareLineIntervalMs);
  bool is_led_on = false;
  std::optional<MotorTest> motor_test;
  if (kMode != Mode::kDrive) {
    motor_test.emplace(kMode, loop_start);
  }

  while (true) {
    watchdog_update();
    const absolute_time_t now = get_absolute_time();
    const uint64_t now_us = to_us_since_boot(now);
    const auto now_ms = static_cast<int64_t>(now_us / 1000);

    if (!has_serial_connected && stdio_usb_connected()) {
      has_serial_connected = true;
      print_connection_notes(was_rebooted_by_watchdog, imu_error);
      if (motor_test) {
        motor_test->start_countdown(now);
      }
    }

    if (motor_test) {
      stop_test_on_input(*motor_test);
    } else {
      read_commands(command_reader, latest_command, now_ms);
    }

    if (const auto period_seconds = control_timer.tick(now_us)) {
      const Target target = motor_test
                                ? motor_test->target(now)
                                : speed_target(latest_command.fresh(now_ms));
      const PeriodReport report = drivetrain.run_period(
          target, read_hardware(first_encoder, second_encoder),
          *period_seconds);
      first_motor.set_power(report.first.power);
      second_motor.set_power(report.second.power);

      // Repeated, so a bridge that connects late still sees it.
      if (report.should_pi_shut_down) {
        printf("%s\n", kShutdownLine);
      }
      if (motor_test) {
        motor_test->log(now, report);
      } else {
        const auto imu_reading = has_imu ? imu.read() : std::nullopt;
        print_for_pi(report, imu_reading);
      }
    }

    if (!motor_test && firmware_line_timer.tick(now_us)) {
      print_firmware_line();
    }

    if (led_timer.tick(now_us)) {
      toggle_led(is_led_on);
    }
  }
}

#pragma once

#include <string>

namespace pico_bridge {

// A raw, non-blocking serial port.
class SerialPort {
 public:
  explicit SerialPort(const std::string& path);  // throws on failure
  ~SerialPort();
  SerialPort(const SerialPort&) = delete;
  SerialPort& operator=(const SerialPort&) = delete;

  // Both throw once the link is lost.
  void write_text(const std::string& text);
  void read_available(std::string& buffer);  // appends what has arrived

 private:
  int fd_;
};

}  // namespace pico_bridge

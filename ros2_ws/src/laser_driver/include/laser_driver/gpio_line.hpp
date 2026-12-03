// One GPIO output line, found by name (e.g. "PG.06" = Orin header pin 32) and driven through
// the Linux GPIO character device (/dev/gpiochipN, kernel uAPI v2). No ROS in here and no
// library needed: the same ioctls libgpiod uses, so it doesn't matter which libgpiod version
// the host has.
//
// While this object holds the line, nothing else can claim it (gpioset would report it as
// busy). Destroying it releases the line; what the pin does after that depends on the board's
// pin setup, not on this code.

#pragma once

#include <cstdint>
#include <string>

namespace laser_driver {

class GpioLine {
public:
  GpioLine() = default;
  ~GpioLine() { close(); }
  GpioLine(const GpioLine &) = delete;
  GpioLine &operator=(const GpioLine &) = delete;

  // Searches every /dev/gpiochip* for a line called `name`, claims it as an output and drives
  // it to `initial` in the same step (so it never glitches the other way). On failure returns
  // false and puts the reason in `error`.
  bool open(const std::string &name, bool initial, std::string &error);

  // Drives the line high (true) or low (false). Returns false on error (errno says which).
  bool set(bool value);

  void close();
  bool is_open() const { return fd_ >= 0; }
  const std::string &chip() const { return chip_; }  // e.g. /dev/gpiochip0
  uint32_t offset() const { return offset_; }        // line number on that chip

private:
  int fd_ = -1;
  std::string chip_;
  uint32_t offset_ = 0;
};

}  // namespace laser_driver

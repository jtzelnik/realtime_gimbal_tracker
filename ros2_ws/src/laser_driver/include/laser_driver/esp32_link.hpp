// The USB serial link to the ESP32 that switches the laser (firmware/laser_esp32). No ROS in
// here. Protocol (details in the firmware): the computer sends '1' (on for 200 ms), '0' (off)
// or '?' (state); the ESP32 answers in text lines starting with "laser_esp32".

#pragma once

#include <string>
#include <vector>

namespace laser_driver {

class Esp32Link {
public:
  Esp32Link() = default;
  ~Esp32Link() { close(); }
  Esp32Link(const Esp32Link &) = delete;
  Esp32Link &operator=(const Esp32Link &) = delete;

  // Opens `path` (e.g. /dev/serial/by-id/usb-Silicon_Labs_...) at 115200 baud, raw. On
  // failure returns false and puts the reason in `error`.
  bool open(const std::string &path, std::string &error);

  // Sends the characters in `text`. False on failure (errno says why: EIO = unplugged).
  bool send(const std::string &text);

  // Never waits: returns the complete lines received since the last call, without their
  // line endings ("\r\n"). An unfinished line is kept for the next call.
  std::vector<std::string> read_lines();

  void close();

private:
  int fd_ = -1;
  std::string partial_;  // received bytes of a line that hasn't ended yet
};

// "usb-FTDI_..., usb-Silicon_Labs_...": the names in /dev/serial/by-id/, for error messages.
std::string list_serial_by_id();

}  // namespace laser_driver

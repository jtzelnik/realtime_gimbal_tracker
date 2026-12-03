// Minimal raw serial port for Linux (POSIX termios). No ROS in here.

#pragma once

#include <sys/types.h>

#include <cstddef>
#include <cstdint>
#include <string>

namespace tfmini_driver {

class SerialPort {
public:
  SerialPort() = default;
  ~SerialPort() { close(); }
  SerialPort(const SerialPort &) = delete;
  SerialPort &operator=(const SerialPort &) = delete;

  // Opens `path` (e.g. /dev/ttyTHS1) at `baud`: 8 data bits, no parity, 1 stop bit, no flow
  // control, raw bytes. On failure returns false and puts the reason in `error`.
  bool open(const std::string &path, int baud, std::string &error);

  // Waits up to 0.1 s for data. Returns the number of bytes read (> 0), 0 if nothing
  // arrived in that time, or -1 on an error (errno says which).
  ssize_t read(uint8_t *buf, std::size_t len);

  void close();
  bool is_open() const { return fd_ >= 0; }

private:
  int fd_ = -1;
};

}  // namespace tfmini_driver

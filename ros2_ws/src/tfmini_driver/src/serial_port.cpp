#include "tfmini_driver/serial_port.hpp"

#include <fcntl.h>
#include <linux/serial.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace tfmini_driver {

namespace {

// termios wants a speed constant, not a number. These are the rates the TFmini Plus
// accepts (115200 is its factory default).
speed_t to_speed(int baud) {
  switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return B0;
  }
}

std::string with_errno(const std::string &what) { return what + ": " + std::strerror(errno); }

}  // namespace

bool SerialPort::open(const std::string &path, int baud, std::string &error) {
  close();
  const speed_t speed = to_speed(baud);
  if (speed == B0) {
    error = "unsupported baud rate " + std::to_string(baud);
    return false;
  }
  // O_NOCTTY: don't let this port become the process's controlling terminal.
  const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (fd < 0) {
    error = with_errno("cannot open " + path);
    return false;
  }
  termios tio{};
  if (tcgetattr(fd, &tio) != 0) {
    error = with_errno("cannot read settings of " + path);
    ::close(fd);
    return false;
  }
  // Raw mode: bytes in = bytes out. Above all no echo: an echoing port would send every
  // received byte back out of TX, i.e. into the sensor's command input.
  cfmakeraw(&tio);                     // also sets 8 data bits, no parity
  tio.c_cflag |= CLOCAL | CREAD;       // ignore modem control lines, enable the receiver
  tio.c_cflag &= ~(CSTOPB | CRTSCTS);  // 1 stop bit, no hardware flow control
  tio.c_cc[VMIN] = 0;                  // read() returns as soon as any byte is there,
  tio.c_cc[VTIME] = 1;                 // or after 0.1 s with none (so the loop can stop)
  if (cfsetispeed(&tio, speed) != 0 || cfsetospeed(&tio, speed) != 0 ||
      tcsetattr(fd, TCSANOW, &tio) != 0) {
    error = with_errno("cannot configure " + path);
    ::close(fd);
    return false;
  }
  tcflush(fd, TCIFLUSH);  // drop whatever arrived before we were listening

  // USB-serial adapters collect received bytes before passing them to Linux: an FTDI chip
  // waits up to 16 ms by default, which would add up to 16 ms of delay and jitter to every
  // reading. ASYNC_LOW_LATENCY asks the driver for its minimum (1 ms on FTDI). Ports that
  // don't support the request refuse it; that's fine, so failures are ignored here.
  low_latency_ = false;
  serial_struct ss{};
  if (ioctl(fd, TIOCGSERIAL, &ss) == 0) {
    ss.flags |= ASYNC_LOW_LATENCY;
    low_latency_ = ioctl(fd, TIOCSSERIAL, &ss) == 0;
  }
  fd_ = fd;
  return true;
}

ssize_t SerialPort::read(uint8_t *buf, std::size_t len) {
  if (fd_ < 0) {
    errno = EBADF;
    return -1;
  }
  ssize_t n;
  do {
    n = ::read(fd_, buf, len);
  } while (n < 0 && errno == EINTR);  // interrupted by a signal: just try again
  return n;
}

void SerialPort::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

}  // namespace tfmini_driver

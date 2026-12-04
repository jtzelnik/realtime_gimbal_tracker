#include "laser_driver/esp32_link.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <system_error>

namespace laser_driver {

namespace {

std::string with_errno(const std::string &what) { return what + ": " + std::strerror(errno); }

// The ESP32's lines are ~25 characters; anything longer is noise and gets cut here.
constexpr std::size_t kMaxLine = 200;

}  // namespace

bool Esp32Link::open(const std::string &path, std::string &error) {
  close();
  // O_NONBLOCK only for opening: without it, opening a serial port can wait for a modem
  // "carrier" signal that a USB-serial chip never sends. It's switched off again below.
  // O_NOCTTY: don't let this port become the process's controlling terminal.
  const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC | O_NONBLOCK);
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
  // Raw mode: bytes in = bytes out, no echo, no line editing.
  cfmakeraw(&tio);                     // also sets 8 data bits, no parity
  tio.c_cflag |= CLOCAL | CREAD;       // ignore modem control lines, enable the receiver
  tio.c_cflag &= ~(CSTOPB | CRTSCTS);  // 1 stop bit, no hardware flow control
  tio.c_cc[VMIN] = 0;                  // read() returns at once with whatever has arrived,
  tio.c_cc[VTIME] = 0;                 // possibly nothing: the node polls 50 times a second
  if (cfsetispeed(&tio, B115200) != 0 || cfsetospeed(&tio, B115200) != 0 ||
      tcsetattr(fd, TCSANOW, &tio) != 0) {
    error = with_errno("cannot configure " + path);
    ::close(fd);
    return false;
  }
  const int flags = fcntl(fd, F_GETFL);
  if (flags < 0 || fcntl(fd, F_SETFL, flags & ~O_NONBLOCK) != 0) {
    error = with_errno("cannot configure " + path);
    ::close(fd);
    return false;
  }
  tcflush(fd, TCIOFLUSH);  // drop anything left over from before we opened it
  fd_ = fd;
  partial_.clear();
  return true;
}

bool Esp32Link::send(const std::string &text) {
  if (fd_ < 0) {
    errno = EBADF;
    return false;
  }
  const char *p = text.data();
  std::size_t left = text.size();
  while (left > 0) {
    const ssize_t n = ::write(fd_, p, left);
    if (n < 0) {
      if (errno == EINTR) {
        continue;  // interrupted by a signal before anything was sent: try again
      }
      return false;
    }
    p += n;
    left -= static_cast<std::size_t>(n);
  }
  return true;
}

std::vector<std::string> Esp32Link::read_lines() {
  std::vector<std::string> lines;
  if (fd_ < 0) {
    return lines;
  }
  char buf[256];
  for (;;) {
    const ssize_t n = ::read(fd_, buf, sizeof buf);
    if (n <= 0) {
      break;  // nothing more waiting (an unplugged device also reads as nothing; send() fails)
    }
    for (ssize_t i = 0; i < n; ++i) {
      const char c = buf[i];
      if (c == '\n') {
        lines.push_back(partial_);
        partial_.clear();
      } else if (c != '\r' && partial_.size() < kMaxLine) {
        partial_ += c;
      }
    }
  }
  return lines;
}

void Esp32Link::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

std::string list_serial_by_id() {
  std::vector<std::string> names;
  std::error_code ec;
  std::filesystem::directory_iterator it("/dev/serial/by-id", ec);
  for (; !ec && it != std::filesystem::directory_iterator(); it.increment(ec)) {
    names.push_back(it->path().filename().string());
  }
  if (names.empty()) {
    return "none";
  }
  std::sort(names.begin(), names.end());
  std::string out;
  for (const auto &name : names) {
    out += (out.empty() ? "" : ", ") + name;
  }
  return out;
}

}  // namespace laser_driver

#include "laser_driver/gpio_line.hpp"

#include <dirent.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <vector>

namespace laser_driver {

bool GpioLine::open(const std::string &name, bool initial, std::string &error) {
  close();

  // Every GPIO controller appears as /dev/gpiochip<N>. The Orin has several (main SoC, the
  // always-on block, expanders); the line could be on any of them, so look through all.
  std::vector<std::string> chips;
  if (DIR *dir = opendir("/dev")) {
    while (const dirent *entry = readdir(dir)) {
      if (std::strncmp(entry->d_name, "gpiochip", 8) == 0) {
        chips.push_back(std::string("/dev/") + entry->d_name);
      }
    }
    closedir(dir);
  }
  std::sort(chips.begin(), chips.end());
  if (chips.empty()) {
    error = "no /dev/gpiochip* devices found";
    return false;
  }

  std::string open_errors;  // chips we couldn't open, reported if the line isn't found
  for (const std::string &path : chips) {
    const int chip_fd = ::open(path.c_str(), O_RDWR | O_CLOEXEC);
    if (chip_fd < 0) {
      open_errors += " " + path + " (" + std::strerror(errno) + ")";
      continue;
    }
    gpiochip_info chip_info{};
    if (ioctl(chip_fd, GPIO_GET_CHIPINFO_IOCTL, &chip_info) == 0) {
      for (uint32_t line = 0; line < chip_info.lines; ++line) {
        gpio_v2_line_info info{};
        info.offset = line;
        if (ioctl(chip_fd, GPIO_V2_GET_LINEINFO_IOCTL, &info) != 0 || name != info.name) {
          continue;
        }
        // Found it: claim it as an output with its starting value set in the same request.
        gpio_v2_line_request request{};
        request.offsets[0] = line;
        request.num_lines = 1;
        std::strncpy(request.consumer, "laser_driver", sizeof(request.consumer) - 1);
        request.config.flags = GPIO_V2_LINE_FLAG_OUTPUT;
        request.config.num_attrs = 1;
        request.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
        request.config.attrs[0].attr.values = initial ? 1 : 0;
        request.config.attrs[0].mask = 1;  // the value applies to line 0 of this request
        if (ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &request) != 0) {
          error = "cannot claim " + name + " (" + path + " line " + std::to_string(line) +
                  "): " + std::strerror(errno);
          ::close(chip_fd);
          return false;
        }
        ::close(chip_fd);  // the line's own file descriptor stays valid without the chip's
        fd_ = request.fd;
        chip_ = path;
        offset_ = line;
        return true;
      }
    }
    ::close(chip_fd);
  }
  error = "no GPIO line named " + name;
  if (!open_errors.empty()) {
    error += "; could not open:" + open_errors;
  }
  return false;
}

bool GpioLine::set(bool value) {
  if (fd_ < 0) {
    errno = EBADF;
    return false;
  }
  gpio_v2_line_values values{};
  values.mask = 1;  // change line 0 of the request...
  values.bits = value ? 1 : 0;  // ...to this
  return ioctl(fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &values) == 0;
}

void GpioLine::close() {
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

}  // namespace laser_driver

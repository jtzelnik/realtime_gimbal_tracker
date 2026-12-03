// tfmini_node: Benewake TFmini Plus single-point lidar -> sensor_msgs/Range on ~/range
// (/tfmini/range with the node name "tfmini").
//
// A dedicated thread blocks on the serial port and publishes each reading the moment its
// last byte arrives, stamped with that arrival time. Nothing waits in an executor queue, so
// the delay this adds on top of the sensor's own is about the time to transfer 9 bytes
// (~0.8 ms at 115200 baud). The executor (rclcpp::spin) only runs the watchdog timer.
//
// Range values, following REP 117 (the ROS convention for range sensors):
//   a number   valid reading, metres
//   +inf       nothing usable detected (return too weak, or farther than max_range)
//   -inf       closer than min_range (the sensor's 10 cm blind zone)
//   NaN        reading invalid (sensor saturated: strength 65535, or flagged distance 0)

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "tfmini_driver/frame_parser.hpp"
#include "tfmini_driver/serial_port.hpp"

using namespace std::chrono_literals;

namespace tfmini_driver {

namespace {
int64_t steady_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
}  // namespace

class TfminiNode : public rclcpp::Node {
public:
  TfminiNode() : Node("tfmini") {
    path_ = declare_parameter<std::string>("port", "/dev/ttyUSB0");
    baud_ = declare_parameter<int>("baud_rate", 115200);
    meters_per_count_ = declare_parameter<double>("meters_per_count", 0.01);
    min_strength_ = declare_parameter<int>("min_strength", 100);
    // Every message is a copy of this one with the stamp and range filled in.
    template_.header.frame_id = declare_parameter<std::string>("frame_id", "tfmini_range_frame");
    template_.radiation_type = sensor_msgs::msg::Range::INFRARED;
    template_.field_of_view = static_cast<float>(declare_parameter<double>("field_of_view", 0.0628));
    template_.min_range = static_cast<float>(declare_parameter<double>("min_range", 0.1));
    template_.max_range = static_cast<float>(declare_parameter<double>("max_range", 12.0));

    // SensorDataQoS = Best Effort, keep the last 5: a late reading is dropped, never resent.
    // Subscribers must not ask for Reliable (RViz's Range display: set Best Effort).
    pub_ = create_publisher<sensor_msgs::msg::Range>("~/range", rclcpp::SensorDataQoS());
    watchdog_ = create_wall_timer(5s, [this] { check_data(); });
    reader_ = std::thread([this] { read_loop(); });
  }

  ~TfminiNode() override {
    running_ = false;
    if (reader_.joinable()) {
      reader_.join();  // returns within ~0.1 s: the read timeout
    }
  }

private:
  void read_loop() {
    uint8_t buf[64];
    while (running_ && rclcpp::ok()) {
      if (!serial_.is_open()) {
        open_port();
        continue;
      }
      const ssize_t n = serial_.read(buf, sizeof buf);
      if (n < 0) {
        const int err = errno;
        RCLCPP_ERROR(get_logger(), "reading %s failed: %s; reopening", path_.c_str(),
                     std::strerror(err));
        serial_.close();
        port_open_ = false;
        continue;
      }
      if (n == 0) {
        continue;  // 0.1 s without a byte; the watchdog complains if that goes on
      }
      const rclcpp::Time stamp = now();
      for (ssize_t i = 0; i < n; ++i) {
        if (const auto frame = parser_.push(buf[i])) {
          publish(*frame, stamp);
        }
      }
      checksum_errors_ = parser_.checksum_errors();
    }
  }

  void open_port() {
    std::string error;
    if (serial_.open(path_, baud_, error)) {
      RCLCPP_INFO(get_logger(), "opened %s at %d baud%s, waiting for data", path_.c_str(), baud_,
                  serial_.low_latency() ? " (USB low-latency mode on)" : "");
      opened_ns_ = steady_ns();
      port_open_ = true;
      return;
    }
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "%s (retrying every second)",
                         error.c_str());
    for (int i = 0; i < 10 && running_ && rclcpp::ok(); ++i) {
      std::this_thread::sleep_for(100ms);
    }
  }

  void publish(const Frame &f, const rclcpp::Time &stamp) {
    if (frames_ == 0) {
      RCLCPP_INFO(get_logger(), "receiving data: distance %u, strength %u, sensor at %.1f degC",
                  static_cast<unsigned>(f.distance), static_cast<unsigned>(f.strength),
                  f.temperature_raw / 8.0 - 256.0);
    }
    auto msg = template_;
    msg.header.stamp = stamp;
    constexpr float inf = std::numeric_limits<float>::infinity();
    if (f.strength < min_strength_) {
      msg.range = inf;
    } else if (f.strength == 65535 || f.distance == 0) {
      msg.range = std::numeric_limits<float>::quiet_NaN();
    } else {
      const auto r = static_cast<float>(f.distance * meters_per_count_);
      msg.range = r < msg.min_range ? -inf : (r > msg.max_range ? inf : r);
    }
    pub_->publish(msg);
    ++frames_;
    last_frame_ns_ = steady_ns();
  }

  // Runs every 5 s on the executor thread: says so if the port is open but silent.
  void check_data() {
    if (!port_open_) {
      return;
    }
    const int64_t quiet_ns = steady_ns() - std::max(last_frame_ns_.load(), opened_ns_.load());
    if (quiet_ns < 2'000'000'000) {
      return;
    }
    const double quiet_s = quiet_ns * 1e-9;
    if (frames_ == 0) {
      RCLCPP_WARN(get_logger(),
                  "no valid data from %s after %.0f s (checksum errors: %llu). Check the wiring "
                  "(sensor TX, green wire -> adapter RXD; sensor RX, white -> adapter TXD; "
                  "red -> 5 V; black -> GND; adapter switch on 3.3 V) and that baud_rate %d "
                  "matches the sensor",
                  path_.c_str(), quiet_s,
                  static_cast<unsigned long long>(checksum_errors_.load()), baud_);
    } else {
      RCLCPP_WARN(get_logger(), "no data from %s for %.1f s (%llu readings before that)",
                  path_.c_str(), quiet_s, static_cast<unsigned long long>(frames_.load()));
    }
  }

  // parameters (set once in the constructor)
  std::string path_;
  int baud_ = 115200;
  double meters_per_count_ = 0.01;
  int min_strength_ = 100;
  sensor_msgs::msg::Range template_;

  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr watchdog_;

  // used only by the reader thread
  SerialPort serial_;
  FrameParser parser_;
  std::thread reader_;

  // shared between the reader thread and the watchdog
  std::atomic<bool> running_{true};
  std::atomic<bool> port_open_{false};
  std::atomic<uint64_t> frames_{0};
  std::atomic<uint64_t> checksum_errors_{0};
  std::atomic<int64_t> last_frame_ns_{0};
  std::atomic<int64_t> opened_ns_{0};
};

}  // namespace tfmini_driver

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<tfmini_driver::TfminiNode>();
  rclcpp::spin(node);  // returns on Ctrl+C
  node.reset();        // stop and join the reader thread before ROS shuts down
  rclcpp::shutdown();
  return 0;
}

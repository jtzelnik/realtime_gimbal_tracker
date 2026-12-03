// laser_node: switches the laser through a GPIO line (default PG.06 = Orin header pin 32,
// which drives the IRLB8721's gate).
//
//   /laser/enable (std_msgs/Bool, in)   true = keep the laser on, false = off now
//   /laser/state  (std_msgs/Bool, out)  what the GPIO is actually doing; sent on every change,
//                                       and a late subscriber gets the latest one
//
// Dead-man rule: "on" only lasts `timeout_ms` (200 ms default) after the last `true`. Whoever
// wants the laser on must keep saying so, e.g. the tracker every frame while it has a lock.
// If that program crashes, hangs or loses the network, the laser turns itself off.
//
// The line is claimed low (off) the moment the node starts and set low again when it exits
// normally (Ctrl+C). The physical kill switch is the backstop for everything else: before the
// node starts, after a hard crash, and during boot.

#include <cerrno>
#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

#include "laser_driver/gpio_line.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

using namespace std::chrono_literals;

namespace laser_driver {

class LaserNode : public rclcpp::Node {
public:
  LaserNode() : Node("laser") {
    line_name_ = declare_parameter<std::string>("gpio_line", "PG.06");
    timeout_ = std::chrono::milliseconds(declare_parameter<int>("timeout_ms", 200));

    std::string error;
    if (!gpio_.open(line_name_, false, error)) {
      throw std::runtime_error(error);
    }
    RCLCPP_INFO(get_logger(),
                "holding %s (%s line %u) low: laser off. It turns on while ~/enable gets "
                "true at least every %lld ms",
                line_name_.c_str(), gpio_.chip().c_str(), gpio_.offset(),
                static_cast<long long>(timeout_.count()));

    // transient_local: keeps the last state and hands it to subscribers that join later
    // (e.g. RViz or a monitor started after the robot)
    state_pub_ = create_publisher<std_msgs::msg::Bool>("~/state", rclcpp::QoS(1).transient_local());
    enable_sub_ = create_subscription<std_msgs::msg::Bool>(
        "~/enable", rclcpp::QoS(10),
        [this](const std_msgs::msg::Bool &msg) { on_enable(msg.data); });
    // checks the dead-man 50 times a second, so "off" comes at most ~20 ms after the timeout
    watchdog_ = create_wall_timer(20ms, [this] { check_deadman(); });
    publish_state();
  }

  ~LaserNode() override {
    if (on_) {
      gpio_.set(false);  // leave it off; then GpioLine's destructor releases the line
    }
  }

private:
  void on_enable(bool want_on) {
    if (want_on) {
      last_on_request_ = std::chrono::steady_clock::now();
    }
    if (want_on != on_) {
      drive(want_on);
    }
  }

  void check_deadman() {
    if (on_ && std::chrono::steady_clock::now() - last_on_request_ > timeout_) {
      RCLCPP_WARN(get_logger(), "no enable=true for %lld ms: laser off",
                  static_cast<long long>(timeout_.count()));
      drive(false);
    }
  }

  void drive(bool on) {
    if (!gpio_.set(on)) {
      const int err = errno;
      RCLCPP_ERROR(get_logger(), "setting %s %s failed: %s", line_name_.c_str(),
                   on ? "high" : "low", std::strerror(err));
      return;
    }
    on_ = on;
    publish_state();
  }

  void publish_state() {
    std_msgs::msg::Bool msg;
    msg.data = on_;
    state_pub_->publish(msg);
  }

  std::string line_name_;
  std::chrono::milliseconds timeout_{200};
  GpioLine gpio_;
  bool on_ = false;
  std::chrono::steady_clock::time_point last_on_request_{};

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr state_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::TimerBase::SharedPtr watchdog_;
};

}  // namespace laser_driver

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    auto node = std::make_shared<laser_driver::LaserNode>();
    rclcpp::spin(node);  // returns on Ctrl+C; the node's destructor then turns the laser off
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("laser"), "%s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}

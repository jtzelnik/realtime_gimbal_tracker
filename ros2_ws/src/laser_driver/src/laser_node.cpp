// laser_node: switches the laser through an ESP32 on USB (firmware/laser_esp32 in this repo),
// whose pin D25 drives the IRLB8721's gate.
//
//   /laser/enable (std_msgs/Bool, in)   true = keep the laser on, false = off now
//   /laser/state  (std_msgs/Bool, out)  what the ESP32 reports its pin doing; sent on every
//                                       change, and a late subscriber gets the latest one
//
// Two dead-man timers, one per link:
//  - Here: "on" only lasts `timeout_ms` (200 ms default) after the last `true`. Whoever wants
//    the laser on must keep saying so, e.g. the tracker every frame while it has a lock. If
//    that program crashes, hangs or loses the network, this node switches the laser off.
//  - On the ESP32: it switches the laser off by itself 200 ms after the last '1' it received.
//    This node sends '1' every 20 ms while the laser should be on ('0' while it shouldn't),
//    so if this node crashes or the USB cable comes out, the laser goes off anyway.
//
// On start it checks that the port really has our firmware on it (it sends "0?" and waits up
// to 3 s for a line starting with "laser_esp32") and refuses to run otherwise.

#include <cctype>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "laser_driver/esp32_link.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

using namespace std::chrono_literals;

namespace laser_driver {

namespace {

// The ESP32 sends a stray byte as its serial port starts up, which lands in front of
// "laser_esp32 ready". Cuts anything before our marker; false if the line doesn't have it.
bool trim_to_ours(std::string &line) {
  const auto at = line.find("laser_esp32");
  if (at == std::string::npos) {
    return false;
  }
  line.erase(0, at);
  return true;
}

// For quoting received text in a log line: unprintable bytes become '.', long lines are cut.
std::string printable(const std::string &s) {
  std::string out;
  for (const char c : s.substr(0, 60)) {
    out += std::isprint(static_cast<unsigned char>(c)) ? c : '.';
  }
  return out;
}

}  // namespace

class LaserNode : public rclcpp::Node {
public:
  LaserNode() : Node("laser") {
    port_ = declare_parameter<std::string>("port", "");
    timeout_ = std::chrono::milliseconds(declare_parameter<int>("timeout_ms", 200));

    std::string error;
    if (!esp_.open(port_, error)) {
      throw std::runtime_error(error + ". USB serial devices plugged in (/dev/serial/by-id/): " +
                               list_serial_by_id());
    }
    handshake();
    RCLCPP_INFO(get_logger(),
                "ESP32 on %s answered: laser off. It turns on while ~/enable gets true at "
                "least every %lld ms",
                port_.c_str(), static_cast<long long>(timeout_.count()));

    // transient_local: keeps the last state and hands it to subscribers that join later
    // (e.g. RViz or a monitor started after the robot)
    state_pub_ = create_publisher<std_msgs::msg::Bool>("~/state", rclcpp::QoS(1).transient_local());
    publish_state(false);
    enable_sub_ = create_subscription<std_msgs::msg::Bool>(
        "~/enable", rclcpp::QoS(10),
        [this](const std_msgs::msg::Bool &msg) { on_enable(msg.data); });
    // 50 times a second: check the dead-man, send '1' or '0', read the ESP32's replies
    timer_ = create_wall_timer(20ms, [this] { tick(); });
  }

  ~LaserNode() override {
    esp_.send("0");  // best effort: if this fails, the ESP32's own timeout switches it off
  }

private:
  // Sends "0?" (= off; what's your state?) every 250 ms until a "laser_esp32" line comes
  // back. Opening the port may restart the ESP32, which then boots for ~0.5 s and prints its
  // boot messages first: hence the repeats and the 3 s.
  void handshake() {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    auto next_ask = std::chrono::steady_clock::now();
    std::vector<std::string> other;  // lines that weren't ours, for the error message
    while (std::chrono::steady_clock::now() < deadline) {
      if (std::chrono::steady_clock::now() >= next_ask) {
        send_or_throw("0?");
        next_ask += 250ms;
      }
      for (auto &line : esp_.read_lines()) {
        if (trim_to_ours(line)) {
          return;
        }
        if (!line.empty() && other.size() < 3) {
          other.push_back(printable(line));
        }
      }
      std::this_thread::sleep_for(10ms);
    }
    std::string message = "no answer from the laser ESP32 on " + port_ +
                          " within 3 s: is laser_esp32 flashed on it, and is this its port? "
                          "USB serial devices plugged in (/dev/serial/by-id/): " +
                          list_serial_by_id();
    if (!other.empty()) {
      message += ". Received instead:";
      for (const auto &line : other) {
        message += " [" + line + "]";
      }
    }
    throw std::runtime_error(message);
  }

  void on_enable(bool want_on) {
    if (want_on) {
      last_on_request_ = std::chrono::steady_clock::now();
    }
    if (want_on != on_) {
      on_ = want_on;
      send_command();  // now, not at the next tick
    }
  }

  void tick() {
    if (on_ && std::chrono::steady_clock::now() - last_on_request_ > timeout_) {
      RCLCPP_WARN(get_logger(), "no enable=true for %lld ms: laser off",
                  static_cast<long long>(timeout_.count()));
      on_ = false;
    }
    send_command();
    for (auto &line : esp_.read_lines()) {
      if (trim_to_ours(line)) {
        on_reply(line);
      }
    }
  }

  // `line` starts with "laser_esp32"; everything else (e.g. its boot messages after a
  // restart) never gets here.
  void on_reply(const std::string &line) {
    if (line == "laser_esp32 on") {
      publish_state(true);
    } else if (line == "laser_esp32 off") {
      publish_state(false);
    } else if (line == "laser_esp32 off: timeout") {
      publish_state(false);
      if (on_) {
        RCLCPP_WARN(get_logger(),
                    "the ESP32 switched the laser off by itself: no '1' reached it for 200 ms "
                    "(USB stalled, or this node was held up). Back on with the next '1'");
      }
    } else if (line == "laser_esp32 ready") {
      publish_state(false);
      RCLCPP_WARN(get_logger(), "the ESP32 restarted (power dip, its EN button, or a USB reset)");
    }
  }

  void send_command() { send_or_throw(on_ ? "1" : "0"); }

  // A failed send means the ESP32 is gone (unplugged: errno EIO). Stop the node loudly; the
  // laser is off either way (no '1' for 200 ms, or no power to the ESP32 at all).
  void send_or_throw(const char *text) {
    if (!esp_.send(text)) {
      const int err = errno;
      throw std::runtime_error("lost the laser ESP32 on " + port_ + " (" + std::strerror(err) +
                               "): unplugged? The laser is off: the ESP32 switches it off "
                               "200 ms after the last '1'");
    }
  }

  void publish_state(bool on) {
    if (state_known_ && on == state_) {
      return;  // only changes are published
    }
    state_known_ = true;
    state_ = on;
    std_msgs::msg::Bool msg;
    msg.data = on;
    state_pub_->publish(msg);
  }

  std::string port_;
  std::chrono::milliseconds timeout_{200};
  Esp32Link esp_;
  bool on_ = false;  // what this node asks for
  std::chrono::steady_clock::time_point last_on_request_{};
  bool state_known_ = false;  // what the ESP32 last reported
  bool state_ = false;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr state_pub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace laser_driver

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    auto node = std::make_shared<laser_driver::LaserNode>();
    rclcpp::spin(node);  // returns on Ctrl+C; the node's destructor then sends '0'
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("laser"), "%s", e.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}

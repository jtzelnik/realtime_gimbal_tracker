#include "pan_tilt_hardware/pan_tilt_hardware.hpp"
#include "pan_tilt_hardware/conversions.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <map>
#include <unordered_map>
#include <stdexcept>
#include <string>
#include <utility>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace pan_tilt_hardware {
namespace {
template <typename Map> int required_int(const Map& args, const std::string& key) {
  return std::stoi(args.at(key));
}
template <typename Map> double required_double(const Map& args, const std::string& key) {
  return std::stod(args.at(key));
}
const rclcpp::Logger kLogger = rclcpp::get_logger("pan_tilt_hardware");
}

hardware_interface::CallbackReturn PanTiltHardware::on_init(const hardware_interface::HardwareInfo& info) {
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  try {
    if (info.joints.size() != joints_.size()) {
      throw std::runtime_error("expected exactly two actuated joints");
    }
    port_ = info.hardware_parameters.at("serial_port");
    baud_rate_ = required_int(info.hardware_parameters, "baud_rate");
    speed_ = required_int(info.hardware_parameters, "speed");
    acceleration_ = required_int(info.hardware_parameters, "acceleration");
    if (port_.empty() || baud_rate_ != 1000000 || speed_ < 0 || speed_ > 32767 ||
        acceleration_ < 0 || acceleration_ > 254) {
      throw std::runtime_error("invalid serial, baud, speed, or acceleration setting");
    }
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const auto& spec = info.joints[i];
      auto& j = joints_[i];
      j.name = spec.name;
      if (j.name != "yaw_joint" && j.name != "pitch_joint") {
        throw std::runtime_error("unexpected controlled joint: " + j.name);
      }
      if (spec.command_interfaces.size() != 1 || spec.state_interfaces.size() != 1 ||
          spec.command_interfaces[0].name != hardware_interface::HW_IF_POSITION ||
          spec.state_interfaces[0].name != hardware_interface::HW_IF_POSITION) {
        throw std::runtime_error("each joint must expose position command and position state");
      }
      j.id = required_int(spec.parameters, "servo_id");
      j.zero_ticks = required_int(spec.parameters, "zero_ticks");
      j.direction = required_int(spec.parameters, "direction");
      j.min_rad = required_double(spec.parameters, "min_rad");
      j.max_rad = required_double(spec.parameters, "max_rad");
      if (j.id < 1 || j.id > 253 || j.zero_ticks < 0 || j.zero_ticks > 4095 ||
          (j.direction != -1 && j.direction != 1) || !(j.min_rad < j.max_rad) ||
          j.min_rad < -kPi || j.max_rad > kPi) {
        throw std::runtime_error("invalid ID, zero, direction, or angle limits for " + j.name);
      }
      if (j.min_rad > 0 || j.max_rad < 0) {
        throw std::runtime_error("commissioning limits must include 0 rad");
      }
    }
    if (joints_[0].id == joints_[1].id || joints_[0].name == joints_[1].name) {
      throw std::runtime_error("duplicate joint name or servo ID");
    }
  } catch (const std::exception& e) {
    RCLCPP_ERROR(kLogger, "Invalid robot configuration: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> PanTiltHardware::export_state_interfaces() {
  std::vector<hardware_interface::StateInterface> result;
  result.reserve(joints_.size());
  for (auto& j : joints_) {
    result.emplace_back(j.name, hardware_interface::HW_IF_POSITION, &j.position_rad);
  }
  return result;
}

std::vector<hardware_interface::CommandInterface> PanTiltHardware::export_command_interfaces() {
  std::vector<hardware_interface::CommandInterface> result;
  result.reserve(joints_.size());
  for (auto& j : joints_) {
    result.emplace_back(j.name, hardware_interface::HW_IF_POSITION, &j.command_rad);
  }
  return result;
}

hardware_interface::CallbackReturn PanTiltHardware::on_configure(const rclcpp_lifecycle::State&) {
  if (!servo_.begin(baud_rate_, port_.c_str())) {
    RCLCPP_ERROR(kLogger, "Could not open serial port %s", port_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  opened_ = true;
  for (const auto& j : joints_) {
    if (servo_.Ping(j.id) != j.id) {
      RCLCPP_ERROR(kLogger, "STS servo ID %d (%s) did not respond", j.id, j.name.c_str());
      servo_.end();
      opened_ = false;
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool PanTiltHardware::update_state(Joint& j) {
  const int ticks = servo_.ReadPos(j.id);
  if (ticks < 0 || ticks > 4095) {
    RCLCPP_ERROR(kLogger,
      "Bad position or timeout from %s (ID %d): %d", j.name.c_str(), j.id, ticks);
    return false;
  }
  j.position_rad = ticks_to_radians(ticks, j.zero_ticks, j.direction);
  return true;
}

hardware_interface::CallbackReturn PanTiltHardware::on_activate(const rclcpp_lifecycle::State&) {
  // Match the original arm interface: initialize command to measured state.
  // Starting away from the calibrated zero or command-limit interval is allowed.
  for (auto& j : joints_) {
    if (!update_state(j)) {
      RCLCPP_ERROR(kLogger, "%s position unreadable; refusing activation", j.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    j.command_rad = j.position_rad;
    j.last_sent_ticks = -1;
  }
  for (const auto& j : joints_) {
    const int ticks = radians_to_ticks(j.position_rad, j.zero_ticks, j.direction);
    if (servo_.WritePosEx(j.id, ticks, speed_, acceleration_) != 1) {
      RCLCPP_ERROR(kLogger, "Failed to set safe hold target on ID %d", j.id);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  for (const auto& j : joints_) {
    if (servo_.EnableTorque(j.id, 1) != 1) {
      RCLCPP_ERROR(kLogger, "Failed enabling torque for servo %d", j.id);
      for (const auto& other : joints_) servo_.EnableTorque(other.id, 0);
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  for (auto& j : joints_) j.last_sent_ticks = radians_to_ticks(j.position_rad, j.zero_ticks, j.direction);
  active_ = true;
  RCLCPP_INFO(kLogger, "Servo torque enabled; holding measured positions (not commanding zero)");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PanTiltHardware::on_deactivate(const rclcpp_lifecycle::State&) {
  active_ = false;
  // CAUTION: motor power removal may allow the mechanism to fall under gravity.
  if (opened_) for (const auto& j : joints_) servo_.EnableTorque(j.id, 0);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PanTiltHardware::on_cleanup(const rclcpp_lifecycle::State&) {
  active_ = false;
  if (opened_) {
    for (const auto& j : joints_) servo_.EnableTorque(j.id, 0);
    servo_.end();
    opened_ = false;
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn PanTiltHardware::on_shutdown(const rclcpp_lifecycle::State& state) {
  return on_cleanup(state);
}

hardware_interface::CallbackReturn PanTiltHardware::on_error(const rclcpp_lifecycle::State& state) {
  return on_cleanup(state);
}

hardware_interface::return_type PanTiltHardware::read(const rclcpp::Time&, const rclcpp::Duration&) {
  for (auto& j : joints_) {
    if (!update_state(j)) return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type PanTiltHardware::write(const rclcpp::Time&, const rclcpp::Duration&) {
  if (!active_) return hardware_interface::return_type::OK;
  for (auto& j : joints_) {
    if (!std::isfinite(j.command_rad)) {
      RCLCPP_ERROR(kLogger, "%s got non-finite command", j.name.c_str());
      return hardware_interface::return_type::ERROR;
    }
    // Preserve the startup hold even if the measured joint starts outside the
    // configured command limits. Clamp only genuinely changed commands, not
    // the existing hold target: clamping the initial hold would cause a jump.
    const int requested_ticks = radians_to_ticks(j.command_rad, j.zero_ticks, j.direction);
    if (requested_ticks == j.last_sent_ticks) continue;
    const double bounded = std::clamp(j.command_rad, j.min_rad, j.max_rad);
    const int ticks = std::clamp(radians_to_ticks(bounded, j.zero_ticks, j.direction), 0, 4095);
    if (ticks == j.last_sent_ticks) continue;
    if (servo_.WritePosEx(j.id, ticks, speed_, acceleration_) != 1) {
      RCLCPP_ERROR(kLogger, "Write failed: %s, ID %d", j.name.c_str(), j.id);
      return hardware_interface::return_type::ERROR;
    }
    j.last_sent_ticks = ticks;
  }
  return hardware_interface::return_type::OK;
}
}  // namespace pan_tilt_hardware
PLUGINLIB_EXPORT_CLASS(pan_tilt_hardware::PanTiltHardware, hardware_interface::SystemInterface)

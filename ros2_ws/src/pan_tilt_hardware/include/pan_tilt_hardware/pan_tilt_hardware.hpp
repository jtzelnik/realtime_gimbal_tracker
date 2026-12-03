#pragma once

#include <array>
#include <limits>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "SMS_STS.h"

namespace pan_tilt_hardware {
class PanTiltHardware : public hardware_interface::SystemInterface {
public:
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo& info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State&) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State&) override;
  hardware_interface::return_type read(const rclcpp::Time&, const rclcpp::Duration&) override;
  hardware_interface::return_type write(const rclcpp::Time&, const rclcpp::Duration&) override;

private:
  struct Joint {
    std::string name;
    int id{-1};
    int zero_ticks{2047};
    int direction{1};
    double min_rad{-3.141592653589793};
    double max_rad{3.141592653589793};
    double position_rad{std::numeric_limits<double>::quiet_NaN()};
    double command_rad{std::numeric_limits<double>::quiet_NaN()};
    int last_sent_ticks{-1};
  };

  bool update_state(Joint& joint);
  std::array<Joint, 2> joints_{};
  SMS_STS servo_{};
  std::string port_;
  int baud_rate_{1000000};
  int speed_{256};
  int acceleration_{2};
  bool opened_{false};
  bool active_{false};
};
}  // namespace pan_tilt_hardware

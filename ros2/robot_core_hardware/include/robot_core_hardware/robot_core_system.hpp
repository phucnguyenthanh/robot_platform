// robot_core_hardware: ros2_control plugin (SystemInterface) for an MCU running robot_core.
// Written against the ROS 2 Lyrical ros2_control API (on_init with HardwareComponentInterfaceParams,
// interfaces created by the framework from the URDF, accessed via set_state / get_command).
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rc_host/rc_host.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace robot_core_hardware
{

class RobotCoreSystem : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces, const std::vector<std::string> & stop_interfaces) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces, const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  struct Joint
  {
    std::string name;               ///< name in the URDF (prefix included)
    uint8_t mcu_index = 0;          ///< joint index on the MCU
    bool cmd[3] = {false, false, false};  ///< has a position/velocity/effort command interface
    bool state_pos = false, state_vel = false;
    rc_host::Mode mode = rc_host::Mode::Position;  ///< mode currently used by the controller
    bool active = false;            ///< a controller currently holds a command interface
  };

  bool parse_joint_name(const std::string & full, size_t & joint, rc_host::Mode & mode) const;
  void init_commands_from_state();

  rc_host::ClientOptions opt_;
  std::unique_ptr<rc_host::RobotClient> client_;
  std::string joint_prefix_;
  bool enable_on_activate_ = true;
  double max_telemetry_age_ms_ = 250.0;
  std::vector<Joint> joints_;
  std::string gpio_name_;
  std::vector<std::string> gpio_states_;
  std::vector<rc_host::JointTarget> targets_;  // buffer reused in write()
  uint64_t reported_async_errors_ = 0;
  bool fault_reported_ = false;
};

}  // namespace robot_core_hardware

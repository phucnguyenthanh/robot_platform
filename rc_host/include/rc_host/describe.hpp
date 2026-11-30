// Generates the ros2_control description (xacro) and controller config from MCU information (GET_INFO).
// Plug in the MCU, run `rc_ctl describe`, and you immediately have a config skeleton for any robot.
#pragma once

#include <string>

#include "rc_host/types.hpp"

namespace rc_host
{

struct DescribeOptions
{
  std::string plugin = "robot_core_hardware/RobotCoreSystem";
  std::string device = "/dev/robot_mcu";
  int baud = 921600;
  int update_rate = 0;   ///< controller_manager rate in Hz; 0 = use the MCU's control_hz
  int telemetry_hz = 0;  ///< 0 = use the MCU's control_hz
};

/// xacro file containing the `<robot_name>_ros2_control` macro (parameters prefix, device, baud).
std::string make_ros2_control_xacro(const RobotInfo & info, const DescribeOptions & opt = {});

/// YAML file for controller_manager: joint_state_broadcaster + a suitable controller for each joint group.
std::string make_controllers_yaml(const RobotInfo & info, const DescribeOptions & opt = {});

}  // namespace rc_host

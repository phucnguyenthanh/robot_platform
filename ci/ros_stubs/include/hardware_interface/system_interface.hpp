// STUB theo API ros2_control Lyrical (on_init(HardwareComponentInterfaceParams), set_state/get_command).
#pragma once
#include <string>
#include <type_traits>
#include <unordered_map>
#include <vector>
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
namespace hardware_interface {
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
struct InterfaceInfo { std::string name, min, max, initial_value, data_type; };
struct ComponentInfo {
  std::string name, type;
  std::vector<InterfaceInfo> command_interfaces, state_interfaces;
  std::unordered_map<std::string, std::string> parameters;
};
struct HardwareInfo {
  std::string name, type;
  std::unordered_map<std::string, std::string> hardware_parameters;
  std::vector<ComponentInfo> joints, sensors, gpios;
};
struct HardwareComponentInterfaceParams { HardwareInfo hardware_info; };
class SystemInterface : public rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface {
 public:
  virtual CallbackReturn on_init(const HardwareComponentInterfaceParams & params);
  virtual return_type prepare_command_mode_switch(const std::vector<std::string> & start, const std::vector<std::string> & stop);
  virtual return_type perform_command_mode_switch(const std::vector<std::string> & start, const std::vector<std::string> & stop);
  virtual return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) = 0;
  virtual return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) = 0;
  // Lyrical: set_state/set_command throw if T does not match the interface type (double)
  template <typename T> void set_state(const std::string &, const T &)
  {
    static_assert(std::is_same_v<T, double>, "double interface: must pass a double");
  }
  template <typename T = double> T get_command(const std::string &) const { return T{}; }
  template <typename T> void set_command(const std::string &, const T &)
  {
    static_assert(std::is_same_v<T, double>, "double interface: must pass a double");
  }
  rclcpp::Logger get_logger() const;
 protected:
  HardwareInfo info_;
};
}  // namespace hardware_interface

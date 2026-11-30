#pragma once
#include <cstdint>
#include "rclcpp_lifecycle/state.hpp"
namespace rclcpp_lifecycle { namespace node_interfaces {
class LifecycleNodeInterface {
 public:
  enum class CallbackReturn : uint8_t { SUCCESS = 97, FAILURE = 98, ERROR = 99 };
  virtual ~LifecycleNodeInterface() = default;
  virtual CallbackReturn on_configure(const State & previous_state);
  virtual CallbackReturn on_cleanup(const State & previous_state);
  virtual CallbackReturn on_shutdown(const State & previous_state);
  virtual CallbackReturn on_activate(const State & previous_state);
  virtual CallbackReturn on_deactivate(const State & previous_state);
  virtual CallbackReturn on_error(const State & previous_state);
};
}}  // namespace rclcpp_lifecycle::node_interfaces

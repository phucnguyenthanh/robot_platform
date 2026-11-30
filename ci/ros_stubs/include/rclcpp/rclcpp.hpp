// Minimal rclcpp STUB: ONLY for syntax/type checking ROS code in CI without ROS 2.
#pragma once
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>
#include "builtin_interfaces/msg/time.hpp"
enum rcl_clock_type_t { RCL_ROS_TIME = 1, RCL_SYSTEM_TIME = 2, RCL_STEADY_TIME = 3 };
namespace rclcpp {
class Duration { public: Duration(int32_t s, uint32_t ns); double seconds() const; };
class Time {
 public:
  Time(int32_t s = 0, uint32_t ns = 0, rcl_clock_type_t c = RCL_ROS_TIME);
  Duration operator-(const Time &) const;
  operator builtin_interfaces::msg::Time() const;
};
class Logger {};
class Clock {};
class NodeOptions {};
class QoS { public: QoS(size_t depth); };
class SensorDataQoS : public QoS { public: SensorDataQoS(); };
class ServicesQoS : public QoS { public: ServicesQoS(); };
enum class CallbackGroupType { MutuallyExclusive, Reentrant };
class CallbackGroup { public: using SharedPtr = std::shared_ptr<CallbackGroup>; };
class TimerBase { public: using SharedPtr = std::shared_ptr<TimerBase>; void cancel(); };
template <class M> class Publisher { public: using SharedPtr = std::shared_ptr<Publisher>; void publish(const M &); };
template <class M> class Subscription { public: using SharedPtr = std::shared_ptr<Subscription>; };
template <class S> class Service { public: using SharedPtr = std::shared_ptr<Service>; };
class Node {
 public:
  explicit Node(const std::string & name, const NodeOptions & o = NodeOptions());
  virtual ~Node();
  template <class T> T declare_parameter(const std::string &, const T & def) { return def; }
  template <class M> typename Publisher<M>::SharedPtr create_publisher(const std::string &, const QoS &) { return {}; }
  template <class M, class F>
  typename Subscription<M>::SharedPtr create_subscription(const std::string &, const QoS &, F &&)
  {
    static_assert(std::is_invocable_v<F, typename M::ConstSharedPtr>, "subscription callback has the wrong type");
    return {};
  }
  template <class S, class F>
  typename Service<S>::SharedPtr create_service(const std::string &, F &&, const QoS & = ServicesQoS(),
                                                CallbackGroup::SharedPtr = nullptr)
  {
    static_assert(std::is_invocable_v<F, std::shared_ptr<typename S::Request>, std::shared_ptr<typename S::Response>>,
                  "service callback has the wrong type");
    return {};
  }
  CallbackGroup::SharedPtr create_callback_group(CallbackGroupType t);
  template <class D, class F> TimerBase::SharedPtr create_wall_timer(D, F &&)
  {
    static_assert(std::is_invocable_v<F>, "timer callback has the wrong type");
    return {};
  }
  Logger get_logger() const;
  Time now() const;
  std::shared_ptr<Clock> get_clock();
};
void init(int argc, char ** argv);
bool shutdown();
namespace executors {
class MultiThreadedExecutor {
 public:
  void add_node(std::shared_ptr<Node> n);
  void remove_node(std::shared_ptr<Node> n);
  void spin();
};
}  // namespace executors
}  // namespace rclcpp
// Log macros: use snprintf so the compiler checks printf formats (-Wformat)
#define RCLCPP_LOG_STUB_(...) ((void)std::snprintf(nullptr, 0, __VA_ARGS__))
#define RCLCPP_DEBUG(logger, ...) ((void)(logger), RCLCPP_LOG_STUB_(__VA_ARGS__))
#define RCLCPP_INFO(logger, ...) ((void)(logger), RCLCPP_LOG_STUB_(__VA_ARGS__))
#define RCLCPP_WARN(logger, ...) ((void)(logger), RCLCPP_LOG_STUB_(__VA_ARGS__))
#define RCLCPP_ERROR(logger, ...) ((void)(logger), RCLCPP_LOG_STUB_(__VA_ARGS__))
#define RCLCPP_WARN_THROTTLE(logger, clock, ms, ...) ((void)(logger), (void)(clock), (void)(ms), RCLCPP_LOG_STUB_(__VA_ARGS__))

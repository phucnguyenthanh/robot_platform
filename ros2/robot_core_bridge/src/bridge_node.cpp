// robot_core_bridge: ROS 2 node connecting a robot_core MCU to ROS, without ros2_control.
//
// Publishes:  joint_states (sensor_msgs/JointState)        - every telemetry frame
//             ~/status (robot_core_msgs/RobotStatus)        - status_rate Hz
//             ~/sensors (robot_core_msgs/SensorReading)     - every SENSOR_DATA frame
//             /diagnostics (diagnostic_msgs/DiagnosticArray) - 1 Hz
// Subscribes: cmd_vel (geometry_msgs/Twist or TwistStamped) - diff_drive profile
//             joint_commands (sensor_msgs/JointState)       - targets by joint name
//             foot_targets (robot_core_msgs/FootTargets)    - legged profile
// Services:   ~/enable (std_srvs/SetBool), ~/estop, ~/clear_fault (std_srvs/Trigger),
//             ~/profile_command (robot_core_msgs/ProfileCommand)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rc_host/rc_host.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_core_msgs/msg/foot_targets.hpp"
#include "robot_core_msgs/msg/robot_status.hpp"
#include "robot_core_msgs/msg/sensor_reading.hpp"
#include "robot_core_msgs/srv/profile_command.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

namespace robot_core_bridge
{

class BridgeNode : public rclcpp::Node
{
public:
  explicit BridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("robot_core_bridge", options)
  {
    rc_host::ClientOptions o;
    o.device = declare_parameter<std::string>("device", "/dev/robot_mcu");
    o.baud = static_cast<int>(declare_parameter<int64_t>("baud", 921600));
    o.request_timeout_ms = static_cast<int>(declare_parameter<int64_t>("request_timeout_ms", 200));
    o.telemetry_hz = static_cast<int>(declare_parameter<int64_t>("telemetry_hz", -1));
    o.heartbeat_ms = static_cast<int>(declare_parameter<int64_t>("heartbeat_ms", 0));
    o.rt_priority = static_cast<int>(declare_parameter<int64_t>("rt_priority", 0));
    o.cpu = static_cast<int>(declare_parameter<int64_t>("cpu", -1));
    o.auto_reconnect = true;
    // Joint calibration (direction/offset) sent to the MCU on every connect; "" = firmware values.
    const std::string calib_file = declare_parameter<std::string>("calibration_file", "");
    if (!calib_file.empty()) {
      std::string err;
      if (!rc_host::load_calibration(calib_file, o.calibration, &err)) {
        throw std::runtime_error("calibration_file: " + err);  // never run with a half-read calibration
      }
      RCLCPP_INFO(get_logger(), "Joint calibration from %s (%zu joints)", calib_file.c_str(),
                  o.calibration.joints.size());
    }
    joint_prefix_ = declare_parameter<std::string>("joint_prefix", "");
    sensor_names_ = declare_parameter<std::vector<std::string>>("sensor_names", std::vector<std::string>{});
    cmd_vel_timeout_ = declare_parameter<double>("cmd_vel_timeout", 0.5);
    const bool stamped = declare_parameter<bool>("cmd_vel_stamped", false);
    auto_enable_ = declare_parameter<bool>("auto_enable", false);
    disable_on_shutdown_ = declare_parameter<bool>("disable_on_shutdown", true);
    const double status_rate = declare_parameter<double>("status_rate", 10.0);

    // --- Publisher ---------------------------------------------------------
    joint_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", rclcpp::SensorDataQoS());
    status_pub_ = create_publisher<robot_core_msgs::msg::RobotStatus>("~/status", 10);
    sensor_pub_ = create_publisher<robot_core_msgs::msg::SensorReading>("~/sensors", rclcpp::SensorDataQoS());
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    // --- Subscribers (regular threads) -------------------------------------
    if (stamped) {
      cmd_vel_stamped_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "cmd_vel", 10, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) { on_cmd_vel(m->twist); });
    } else {
      cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 10, [this](geometry_msgs::msg::Twist::ConstSharedPtr m) { on_cmd_vel(*m); });
    }
    joint_cmd_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_commands", 10, [this](sensor_msgs::msg::JointState::ConstSharedPtr m) { on_joint_commands(*m); });
    foot_sub_ = create_subscription<robot_core_msgs::msg::FootTargets>(
      "foot_targets", 10, [this](robot_core_msgs::msg::FootTargets::ConstSharedPtr m) { on_feet(*m); });

    // --- Services: separate callback group because these commands wait for an ACK ---
    srv_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    enable_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/enable",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
             std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        fill(res, client_->enable(req->data));
      },
      rclcpp::ServicesQoS(), srv_group_);
    estop_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/estop",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> res) { fill(res, client_->estop()); },
      rclcpp::ServicesQoS(), srv_group_);
    clear_srv_ = create_service<std_srvs::srv::Trigger>(
      "~/clear_fault",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> res) { fill(res, client_->clear_fault()); },
      rclcpp::ServicesQoS(), srv_group_);
    profile_srv_ = create_service<robot_core_msgs::srv::ProfileCommand>(
      "~/profile_command",
      [this](const std::shared_ptr<robot_core_msgs::srv::ProfileCommand::Request> req,
             std::shared_ptr<robot_core_msgs::srv::ProfileCommand::Response> res) {
        rc_host::Result r = client_->profile_command(req->cmd, req->data);
        res->error = static_cast<int8_t>(std::max(-128, static_cast<int>(r.code)));
        res->message = r.message();
      },
      rclcpp::ServicesQoS(), srv_group_);

    // --- MCU connection -----------------------------------------------------
    client_ = std::make_unique<rc_host::RobotClient>(o);
    client_->set_logger([this](rc_host::LogLevel l, const std::string & m) {
      switch (l) {
        case rc_host::LogLevel::Debug: RCLCPP_DEBUG(get_logger(), "%s", m.c_str()); break;
        case rc_host::LogLevel::Info: RCLCPP_INFO(get_logger(), "%s", m.c_str()); break;
        case rc_host::LogLevel::Warn: RCLCPP_WARN(get_logger(), "%s", m.c_str()); break;
        case rc_host::LogLevel::Error: RCLCPP_ERROR(get_logger(), "%s", m.c_str()); break;
      }
    });
    client_->on_connection([this](bool up) {
      if (up) {
        cache_info();
        RCLCPP_INFO(get_logger(), "Connected to MCU \"%s\" (profile %s, %zu joints)", info_.name.c_str(),
                    info_.profile.c_str(), info_.joints.size());
      } else {
        RCLCPP_WARN(get_logger(), "Lost connection to the MCU, retrying...");
      }
    });
    client_->on_joint_states([this](const rc_host::JointStates & js) { publish_joints(js); });
    client_->on_sensor([this](const rc_host::SensorReading & s) { publish_sensor(s); });

    status_timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / std::max(0.1, status_rate)),
                                      [this] { publish_status(); });
    diag_timer_ = create_wall_timer(1s, [this] { publish_diagnostics(); });
    cmd_vel_timer_ = create_wall_timer(50ms, [this] { check_cmd_vel_timeout(); });
    connect_timer_ = create_wall_timer(1s, [this] { try_connect(); });
    try_connect();
  }

  ~BridgeNode() override
  {
    if (client_ && client_->connected() && disable_on_shutdown_) {
      client_->enable(false);
    }
    if (client_) {
      client_->disconnect();
    }
  }

private:
  void try_connect()
  {
    if (client_->connected() || connected_once_) {
      connect_timer_->cancel();  // after the first time, rc_host reconnects by itself
      return;
    }
    rc_host::Result r = client_->connect();
    if (!r) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000, "Cannot connect to %s yet (%s), retrying every second",
                           client_->options().device.c_str(), r.message());
      return;
    }
    connected_once_ = true;
    connect_timer_->cancel();
    cache_info();
    RCLCPP_INFO(get_logger(), "Connected to MCU \"%s\" (profile %s, %zu joints)", info_.name.c_str(),
                info_.profile.c_str(), info_.joints.size());
    if (auto_enable_) {
      rc_host::Result e = client_->enable(true);
      RCLCPP_INFO(get_logger(), "auto_enable: %s", e.message());
    }
  }

  void cache_info()
  {
    std::lock_guard<std::mutex> lk(info_mtx_);
    info_ = client_->info();
    names_.clear();
    for (const auto & j : info_.joints) {
      names_.push_back(joint_prefix_ + j.name);
    }
  }

  int index_of(const std::string & ros_name)
  {
    std::string n = ros_name;
    if (!joint_prefix_.empty() && n.rfind(joint_prefix_, 0) == 0) {
      n = n.substr(joint_prefix_.size());
    }
    std::lock_guard<std::mutex> lk(info_mtx_);
    return info_.index_of(n);
  }

  template <typename Res>
  void fill(Res & res, rc_host::Result r)
  {
    res->success = r.ok();
    res->message = r.message();
  }

  // ---- Commands from ROS ---------------------------------------------------
  void on_cmd_vel(const geometry_msgs::msg::Twist & t)
  {
    {
      std::lock_guard<std::mutex> lk(info_mtx_);
      if (info_.profile != "diff_drive") {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Ignoring cmd_vel: MCU profile is \"%s\"",
                             info_.profile.c_str());
        return;
      }
    }
    const float v = static_cast<float>(t.linear.x), w = static_cast<float>(t.angular.z);
    if (!client_->post_twist(v, w)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Could not send cmd_vel (not connected)");
      return;
    }
    last_cmd_vel_ = now();
    moving_ = (v != 0.0f || w != 0.0f);
  }

  void check_cmd_vel_timeout()
  {
    // If the cmd_vel source goes silent, actively stop the vehicle instead of waiting for the MCU watchdog.
    if (moving_ && cmd_vel_timeout_ > 0 && (now() - last_cmd_vel_).seconds() > cmd_vel_timeout_) {
      client_->post_twist(0.0f, 0.0f);
      moving_ = false;
      RCLCPP_INFO(get_logger(), "cmd_vel silent for more than %.2f s: stopping the vehicle", cmd_vel_timeout_);
    }
  }

  void on_joint_commands(const sensor_msgs::msg::JointState & m)
  {
    rc_host::Mode mode;
    const std::vector<double> * vals;
    if (!m.position.empty()) {
      mode = rc_host::Mode::Position;
      vals = &m.position;
    } else if (!m.velocity.empty()) {
      mode = rc_host::Mode::Velocity;
      vals = &m.velocity;
    } else if (!m.effort.empty()) {
      mode = rc_host::Mode::Effort;
      vals = &m.effort;
    } else {
      return;
    }
    if (vals->size() != m.name.size()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "joint_commands: number of names and values differ");
      return;
    }
    std::vector<rc_host::JointTarget> t;
    t.reserve(m.name.size());
    for (size_t i = 0; i < m.name.size(); i++) {
      int idx = index_of(m.name[i]);
      if (idx < 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "joint_commands: no joint \"%s\"",
                             m.name[i].c_str());
        continue;
      }
      if (std::isfinite((*vals)[i])) {
        t.push_back({static_cast<uint8_t>(idx), mode, static_cast<float>((*vals)[i])});
      }
    }
    if (!t.empty() && !client_->post_joint_targets(t)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Could not send joint_commands (not connected)");
    }
  }

  void on_feet(const robot_core_msgs::msg::FootTargets & m)
  {
    std::vector<rc_host::FootTarget> f;
    for (const auto & ft : m.feet) {
      f.push_back({ft.leg, static_cast<float>(ft.position.x), static_cast<float>(ft.position.y),
                   static_cast<float>(ft.position.z)});
    }
    if (!f.empty() && !client_->post_feet(f)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Could not send foot_targets (not connected)");
    }
  }

  // ---- Publishing to ROS (called from the rc_host reader thread; rclcpp publish is thread-safe) ----
  void publish_joints(const rc_host::JointStates & js)
  {
    sensor_msgs::msg::JointState m;
    m.header.stamp = now();
    {
      std::lock_guard<std::mutex> lk(info_mtx_);
      if (names_.size() != js.position.size()) {
        return;
      }
      m.name = names_;
    }
    m.position.assign(js.position.begin(), js.position.end());
    m.velocity.assign(js.velocity.begin(), js.velocity.end());
    joint_pub_->publish(m);
  }

  void publish_sensor(const rc_host::SensorReading & s)
  {
    robot_core_msgs::msg::SensorReading m;
    m.header.stamp = now();
    m.index = s.index;
    if (s.index < sensor_names_.size()) {
      m.name = sensor_names_[s.index];
    }
    m.values = s.values;
    sensor_pub_->publish(m);
  }

  void publish_status()
  {
    const rc_host::Status st = client_->status();
    const rc_host::LinkStats ls = client_->stats();
    robot_core_msgs::msg::RobotStatus m;
    m.header.stamp = now();
    m.connected = client_->connected();
    {
      std::lock_guard<std::mutex> lk(info_mtx_);
      m.robot_name = info_.name;
      m.profile = info_.profile;
    }
    m.state = st.valid ? static_cast<uint8_t>(st.state) : robot_core_msgs::msg::RobotStatus::STATE_UNKNOWN;
    m.faults = st.faults;
    m.fault_names = rc_host::faults_to_string(st.faults);
    m.mcu_rx_ok = st.mcu_rx_ok;
    m.mcu_rx_bad = st.mcu_rx_bad;
    m.host_frames_bad = ls.frames_bad;
    m.host_timeouts = ls.timeouts;
    m.host_async_errors = ls.async_errors;
    m.reconnects = ls.reconnects;
    m.rtt_ms = ls.last_rtt_ms;
    m.telemetry_age_ms = client_->telemetry_age_ms();
    status_pub_->publish(m);
  }

  void publish_diagnostics()
  {
    using diagnostic_msgs::msg::DiagnosticStatus;
    const rc_host::Status st = client_->status();
    const rc_host::LinkStats ls = client_->stats();
    const double age = client_->telemetry_age_ms();
    DiagnosticStatus d;
    d.name = "robot_core: MCU";
    d.hardware_id = client_->options().device;
    if (!client_->connected()) {
      d.level = DiagnosticStatus::ERROR;
      d.message = "Lost connection to the MCU";
    } else if (st.valid && st.state == rc_host::RobotState::Fault) {
      d.level = DiagnosticStatus::ERROR;
      d.message = "FAULT: " + rc_host::faults_to_string(st.faults);
    } else if (st.valid && st.faults) {
      d.level = DiagnosticStatus::WARN;
      d.message = rc_host::faults_to_string(st.faults);
    } else if (age < 0 || age > 500) {
      d.level = DiagnosticStatus::WARN;
      d.message = "No telemetry";
    } else {
      d.level = DiagnosticStatus::OK;
      d.message = st.valid ? rc_host::to_string(st.state) : "OK";
    }
    auto kv = [&](const std::string & k, const std::string & v) {
      diagnostic_msgs::msg::KeyValue x;
      x.key = k;
      x.value = v;
      d.values.push_back(x);
    };
    kv("state", st.valid ? rc_host::to_string(st.state) : "?");
    kv("faults", rc_host::faults_to_string(st.faults));
    kv("telemetry_age_ms", std::to_string(age));
    kv("rtt_ms", std::to_string(ls.last_rtt_ms));
    kv("host_frames_bad", std::to_string(ls.frames_bad));
    kv("host_timeouts", std::to_string(ls.timeouts));
    kv("host_async_errors", std::to_string(ls.async_errors));
    kv("mcu_rx_bad", std::to_string(st.mcu_rx_bad));
    kv("reconnects", std::to_string(ls.reconnects));
    diagnostic_msgs::msg::DiagnosticArray arr;
    arr.header.stamp = now();
    arr.status.push_back(d);
    diag_pub_->publish(arr);
  }

  std::unique_ptr<rc_host::RobotClient> client_;
  std::mutex info_mtx_;
  rc_host::RobotInfo info_;
  std::vector<std::string> names_;
  std::string joint_prefix_;
  std::vector<std::string> sensor_names_;
  double cmd_vel_timeout_ = 0.5;
  bool auto_enable_ = false;
  bool disable_on_shutdown_ = true;
  bool connected_once_ = false;
  bool moving_ = false;
  rclcpp::Time last_cmd_vel_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  rclcpp::Publisher<robot_core_msgs::msg::RobotStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<robot_core_msgs::msg::SensorReading>::SharedPtr sensor_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_stamped_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_sub_;
  rclcpp::Subscription<robot_core_msgs::msg::FootTargets>::SharedPtr foot_sub_;
  rclcpp::CallbackGroup::SharedPtr srv_group_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr estop_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_srv_;
  rclcpp::Service<robot_core_msgs::srv::ProfileCommand>::SharedPtr profile_srv_;
  rclcpp::TimerBase::SharedPtr status_timer_, diag_timer_, cmd_vel_timer_, connect_timer_;
};

}  // namespace robot_core_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<robot_core_bridge::BridgeNode>();
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  exec.remove_node(node);
  node.reset();  // disable the robot (disable_on_shutdown) before rclcpp::shutdown
  rclcpp::shutdown();
  return 0;
}

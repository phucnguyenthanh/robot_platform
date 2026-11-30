#include "robot_core_hardware/robot_core_system.hpp"

#include <chrono>
#include <cmath>
#include <set>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace robot_core_hardware
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
const char * const kModeNames[3] = {hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
                                    hardware_interface::HW_IF_EFFORT};

int mode_index(const std::string & iface)
{
  for (int i = 0; i < 3; i++) {
    if (iface == kModeNames[i]) {
      return i;
    }
  }
  return -1;
}

std::string param(const std::unordered_map<std::string, std::string> & p, const std::string & key,
                  const std::string & def)
{
  auto it = p.find(key);
  return it == p.end() ? def : it->second;
}
}  // namespace

// ---------------------------------------------------------------------------
CallbackReturn RobotCoreSystem::on_init(const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (hardware_interface::SystemInterface::on_init(params) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
  const auto & hp = info_.hardware_parameters;
  try {
    opt_.device = param(hp, "device", "/dev/robot_mcu");
    opt_.baud = std::stoi(param(hp, "baud", "921600"));
    opt_.request_timeout_ms = std::stoi(param(hp, "request_timeout_ms", "200"));
    opt_.telemetry_hz = std::stoi(param(hp, "telemetry_hz", "-1"));
    opt_.rt_priority = std::stoi(param(hp, "rt_priority", "0"));
    opt_.cpu = std::stoi(param(hp, "cpu", "-1"));
    max_telemetry_age_ms_ = std::stod(param(hp, "max_telemetry_age_ms", "250"));
    const std::string en = param(hp, "enable_on_activate", "true");
    enable_on_activate_ = (en == "true" || en == "1" || en == "True");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_logger(), "Invalid <hardware> parameter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  joint_prefix_ = param(hp, "joint_prefix", "");
  opt_.auto_reconnect = true;
  // Joint calibration (direction/offset) sent to the MCU on every connect; "" = firmware values.
  const std::string calib_file = param(hp, "calibration_file", "");
  if (!calib_file.empty()) {
    std::string err;
    if (!rc_host::load_calibration(calib_file, opt_.calibration, &err)) {
      RCLCPP_ERROR(get_logger(), "calibration_file: %s", err.c_str());
      return CallbackReturn::ERROR;
    }
    RCLCPP_INFO(get_logger(), "Joint calibration from %s (%zu joints)", calib_file.c_str(),
                opt_.calibration.joints.size());
  }  // rc_host reconnects by itself; read() still reports an error when telemetry is too old

  joints_.clear();
  for (const auto & j : info_.joints) {
    Joint jt;
    jt.name = j.name;
    for (const auto & ci : j.command_interfaces) {
      int m = mode_index(ci.name);
      if (m < 0) {
        RCLCPP_ERROR(get_logger(), "Joint '%s': command interface '%s' not supported (only position/velocity/effort)",
                     j.name.c_str(), ci.name.c_str());
        return CallbackReturn::ERROR;
      }
      jt.cmd[m] = true;
    }
    for (const auto & si : j.state_interfaces) {
      if (si.name == hardware_interface::HW_IF_POSITION) {
        jt.state_pos = true;
      } else if (si.name == hardware_interface::HW_IF_VELOCITY) {
        jt.state_vel = true;
      } else {
        RCLCPP_ERROR(get_logger(), "Joint '%s': state interface '%s' not supported (only position/velocity)",
                     j.name.c_str(), si.name.c_str());
        return CallbackReturn::ERROR;
      }
    }
    if (!jt.cmd[0] && !jt.cmd[1] && !jt.cmd[2]) {
      RCLCPP_ERROR(get_logger(), "Joint '%s' needs at least one command interface", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    jt.mode = jt.cmd[0] ? rc_host::Mode::Position : jt.cmd[1] ? rc_host::Mode::Velocity : rc_host::Mode::Effort;
    joints_.push_back(jt);
  }
  for (const auto & g : info_.gpios) {
    if (g.name.size() >= 17 && g.name.compare(g.name.size() - 17, 17, "robot_core_status") == 0) {
      gpio_name_ = g.name;
      for (const auto & si : g.state_interfaces) {
        if (si.name != "state" && si.name != "faults" && si.name != "connected") {
          RCLCPP_ERROR(get_logger(), "GPIO '%s': state interface '%s' not supported", g.name.c_str(), si.name.c_str());
          return CallbackReturn::ERROR;
        }
        gpio_states_.push_back(si.name);
      }
    }
  }
  targets_.reserve(joints_.size());
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotCoreSystem::on_configure(const rclcpp_lifecycle::State &)
{
  client_ = std::make_unique<rc_host::RobotClient>(opt_);
  client_->set_logger([this](rc_host::LogLevel l, const std::string & m) {
    if (l == rc_host::LogLevel::Error) {
      RCLCPP_ERROR(get_logger(), "%s", m.c_str());
    } else if (l == rc_host::LogLevel::Warn) {
      RCLCPP_WARN(get_logger(), "%s", m.c_str());
    } else if (l == rc_host::LogLevel::Info) {
      RCLCPP_INFO(get_logger(), "%s", m.c_str());
    }
  });
  rc_host::Result r = client_->connect();
  if (!r) {
    RCLCPP_ERROR(get_logger(), "Cannot connect to the MCU at %s: %s", opt_.device.c_str(), r.message());
    return CallbackReturn::ERROR;
  }
  const rc_host::RobotInfo info = client_->info();
  std::set<int> used;
  for (auto & j : joints_) {
    std::string n = j.name;
    if (!joint_prefix_.empty() && n.rfind(joint_prefix_, 0) == 0) {
      n = n.substr(joint_prefix_.size());
    }
    int idx = info.index_of(n);
    if (idx < 0) {
      RCLCPP_ERROR(get_logger(), "URDF joint '%s' does not exist on MCU \"%s\". Run `rc_ctl info` to see the joint names.",
                   j.name.c_str(), info.name.c_str());
      return CallbackReturn::ERROR;
    }
    j.mcu_index = static_cast<uint8_t>(idx);
    used.insert(idx);
  }
  for (const auto & mj : info.joints) {
    if (!used.count(mj.index)) {
      RCLCPP_WARN(get_logger(), "MCU joint '%s' is not in the URDF: it will not be controlled", mj.name.c_str());
    }
  }
  // Wait for the first telemetry so the initial state is real, not 0
  for (int k = 0; k < 100 && client_->telemetry_age_ms() < 0; k++) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (client_->telemetry_age_ms() < 0) {
    RCLCPP_ERROR(get_logger(), "The MCU sends no telemetry. Set the telemetry_hz parameter > 0.");
    return CallbackReturn::ERROR;
  }
  RCLCPP_INFO(get_logger(), "Connected to MCU \"%s\" (profile %s), %zu joints", info.name.c_str(),
              info.profile.c_str(), joints_.size());
  if (read(rclcpp::Time(0, 0, RCL_ROS_TIME), rclcpp::Duration(0, 0)) != return_type::OK) {
    return CallbackReturn::ERROR;
  }
  init_commands_from_state();
  return CallbackReturn::SUCCESS;
}

void RobotCoreSystem::init_commands_from_state()
{
  // Initial command = current state: activating a controller does not make the robot jump
  rc_host::JointStates js;
  const bool have = client_ && client_->joint_states(js);
  for (const auto & j : joints_) {
    if (j.cmd[0]) {
      double p = (have && j.mcu_index < js.position.size()) ? js.position[j.mcu_index] : 0.0;
      set_command(j.name + "/" + hardware_interface::HW_IF_POSITION, p);
    }
    if (j.cmd[1]) {
      set_command(j.name + "/" + hardware_interface::HW_IF_VELOCITY, 0.0);
    }
    if (j.cmd[2]) {
      set_command(j.name + "/" + hardware_interface::HW_IF_EFFORT, 0.0);
    }
  }
}

CallbackReturn RobotCoreSystem::on_activate(const rclcpp_lifecycle::State &)
{
  if (!client_ || !client_->connected()) {
    RCLCPP_ERROR(get_logger(), "MCU not connected");
    return CallbackReturn::ERROR;
  }
  init_commands_from_state();
  fault_reported_ = false;
  reported_async_errors_ = client_->stats().async_errors;
  if (enable_on_activate_) {
    rc_host::Result r = client_->enable(true);
    if (!r) {
      RCLCPP_ERROR(get_logger(), "MCU rejected ENABLE: %s (in FAULT? run `rc_ctl clear`)", r.message());
      return CallbackReturn::ERROR;
    }
  }
  RCLCPP_INFO(get_logger(), "Activated");
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotCoreSystem::on_deactivate(const rclcpp_lifecycle::State &)
{
  if (client_ && client_->connected()) {
    rc_host::Result r = client_->enable(false);
    if (!r) {
      RCLCPP_WARN(get_logger(), "DISABLE failed: %s", r.message());
    }
  }
  for (auto & j : joints_) {
    j.active = false;
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotCoreSystem::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (client_) {
    client_->disconnect();
    client_.reset();
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn RobotCoreSystem::on_shutdown(const rclcpp_lifecycle::State &)
{
  if (client_ && client_->connected()) {
    client_->enable(false);
  }
  return on_cleanup(rclcpp_lifecycle::State());
}

CallbackReturn RobotCoreSystem::on_error(const rclcpp_lifecycle::State &)
{
  // On any error: ask the MCU to cut power (if still reachable), then return to the unconfigured state
  if (client_ && client_->connected()) {
    client_->enable(false);
  }
  on_cleanup(rclcpp_lifecycle::State());
  return CallbackReturn::SUCCESS;
}

// ---------------------------------------------------------------------------
bool RobotCoreSystem::parse_joint_name(const std::string & full, size_t & joint, rc_host::Mode & mode) const
{
  const size_t slash = full.rfind('/');
  if (slash == std::string::npos) {
    return false;
  }
  const int m = mode_index(full.substr(slash + 1));
  const std::string jn = full.substr(0, slash);
  for (size_t i = 0; i < joints_.size(); i++) {
    if (joints_[i].name == jn && m >= 0) {
      joint = i;
      mode = static_cast<rc_host::Mode>(m);
      return true;
    }
  }
  return false;
}

return_type RobotCoreSystem::prepare_command_mode_switch(const std::vector<std::string> & start,
                                                         const std::vector<std::string> &)
{
  // A joint may only have one active command interface
  std::set<size_t> seen;
  for (const auto & s : start) {
    size_t j;
    rc_host::Mode m;
    if (parse_joint_name(s, j, m) && !seen.insert(j).second) {
      RCLCPP_ERROR(get_logger(), "Joint '%s' was given two command interfaces at once", joints_[j].name.c_str());
      return return_type::ERROR;
    }
  }
  return return_type::OK;
}

return_type RobotCoreSystem::perform_command_mode_switch(const std::vector<std::string> & start,
                                                         const std::vector<std::string> & stop)
{
  size_t j;
  rc_host::Mode m;
  for (const auto & s : stop) {
    if (parse_joint_name(s, j, m) && joints_[j].mode == m) {
      joints_[j].active = false;
    }
  }
  for (const auto & s : start) {
    if (parse_joint_name(s, j, m)) {
      joints_[j].mode = m;
      joints_[j].active = true;
    }
  }
  return return_type::OK;
}

// ---------------------------------------------------------------------------
return_type RobotCoreSystem::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!client_) {
    return return_type::ERROR;
  }
  const rc_host::Status st = client_->status();
  if (!gpio_name_.empty()) {
    for (const auto & s : gpio_states_) {
      double v = 0.0;
      if (s == "state") {
        v = st.valid ? static_cast<double>(st.state) : -1.0;
      } else if (s == "faults") {
        v = static_cast<double>(st.faults);
      } else {
        v = client_->connected() ? 1.0 : 0.0;
      }
      set_state(gpio_name_ + "/" + s, v);
    }
  }
  if (!client_->connected()) {
    RCLCPP_ERROR(get_logger(), "Lost connection to the MCU");
    return return_type::ERROR;
  }
  const double age = client_->telemetry_age_ms();
  if (age < 0 || age > max_telemetry_age_ms_) {
    RCLCPP_ERROR(get_logger(), "Telemetry too old (%.0f ms > %.0f ms)", age, max_telemetry_age_ms_);
    return return_type::ERROR;
  }
  if (st.valid && st.state == rc_host::RobotState::Fault) {
    if (!fault_reported_) {
      RCLCPP_ERROR(get_logger(), "MCU FAULT: %s", rc_host::faults_to_string(st.faults).c_str());
      fault_reported_ = true;
    }
    return return_type::ERROR;
  }
  rc_host::JointStates js;
  if (client_->joint_states(js)) {
    for (const auto & j : joints_) {
      if (j.mcu_index >= js.position.size()) {
        continue;
      }
      if (j.state_pos) {
        set_state(j.name + "/" + hardware_interface::HW_IF_POSITION, static_cast<double>(js.position[j.mcu_index]));
      }
      if (j.state_vel) {
        set_state(j.name + "/" + hardware_interface::HW_IF_VELOCITY, static_cast<double>(js.velocity[j.mcu_index]));
      }
    }
  }
  return return_type::OK;
}

return_type RobotCoreSystem::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  if (!client_) {
    return return_type::ERROR;
  }
  targets_.clear();
  for (const auto & j : joints_) {
    if (!j.active) {
      continue;
    }
    const double v = get_command<double>(j.name + "/" + kModeNames[static_cast<int>(j.mode)]);
    if (std::isfinite(v)) {
      targets_.push_back({j.mcu_index, j.mode, static_cast<float>(v)});
    }
  }
  if (!targets_.empty() && !client_->post_joint_targets(targets_)) {
    RCLCPP_ERROR(get_logger(), "Could not send commands to the MCU");
    return return_type::ERROR;
  }
  const uint64_t errs = client_->stats().async_errors;
  if (errs != reported_async_errors_) {
    RCLCPP_WARN(get_logger(), "MCU rejected %llu commands (last error: %s)",
                static_cast<unsigned long long>(errs - reported_async_errors_),
                rc_host::to_string(client_->last_async_error()));
    reported_async_errors_ = errs;
  }
  return return_type::OK;
}

}  // namespace robot_core_hardware

PLUGINLIB_EXPORT_CLASS(robot_core_hardware::RobotCoreSystem, hardware_interface::SystemInterface)

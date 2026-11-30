// RobotClient: the single point of communication with an MCU running robot_core.
//
//   rc_host::ClientOptions opt;
//   opt.device = "/dev/robot_mcu";
//   rc_host::RobotClient bot(opt);
//   if (!bot.connect()) { ... }
//   bot.enable(true);
//   bot.feet({{0, 0.10f, 0.0f, -0.08f}});
//   rc_host::JointStates js;
//   bot.joint_states(js);
//
// Threads:
//   - reader thread: receives bytes, splits frames, answers pending commands, updates the telemetry cache
//   - supervisor thread: reconnects automatically when the port is lost, sends heartbeats (if enabled)
// Every public function is safe to call from multiple threads.
#pragma once

#include <atomic>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rc_host/calibration.hpp"
#include "rc_host/protocol.hpp"
#include "rc_host/serial_port.hpp"
#include "rc_host/types.hpp"

namespace rc_host
{

struct ClientOptions
{
  std::string device = "/dev/robot_mcu";
  int baud = 921600;
  int request_timeout_ms = 200;  ///< wait for ACK/PONG for each send
  int retries = 2;               ///< number of resends for commands that are safe to repeat (see README)
  bool auto_reconnect = true;
  int reconnect_interval_ms = 1000;
  /// Send PING periodically to keep the MCU watchdog alive when the host sends no commands. 0 = off (default).
  /// WARNING: when enabled, the MCU no longer stops by itself if YOUR APPLICATION hangs while rc_host keeps running.
  int heartbeat_ms = 0;
  /// Set the telemetry rate after connecting. -1 = keep the MCU default.
  int telemetry_hz = -1;
  /// SCHED_FIFO priority for the reader thread (1..99). 0 = unchanged. Requires rtprio permission.
  int rt_priority = 0;
  /// Pin the reader thread to this CPU. -1 = no pinning.
  int cpu = -1;
  /// Joint calibration sent to the MCU during every handshake (connect and reconnect), so it
  /// survives MCU resets. Empty = keep the firmware values. See calibration.hpp / load_calibration().
  /// If it cannot be applied (unknown joint, other robot, MCU ENABLED with different values),
  /// connect() fails: running with the wrong calibration is worse than not running.
  Calibration calibration;
};

class RobotClient
{
public:
  using LogFn = std::function<void(LogLevel, const std::string &)>;

  explicit RobotClient(ClientOptions options = {});
  ~RobotClient();
  RobotClient(const RobotClient &) = delete;
  RobotClient & operator=(const RobotClient &) = delete;

  // ---- Connection --------------------------------------------------------
  /// Open the port, handshake (PING, GET_INFO, version check), start the threads.
  Result connect();
  /// Stop the threads and close the port. Sends no command to the MCU.
  void disconnect();
  bool connected() const { return connected_.load(); }
  /// Robot information obtained during the handshake (a copy).
  RobotInfo info() const;
  const ClientOptions & options() const { return opt_; }

  // ---- Commands that wait for a reply (block up to request_timeout_ms * (retries+1)) --
  Result ping(double * rtt_ms = nullptr);
  Result enable(bool on);
  Result set_joint_targets(const std::vector<JointTarget> & targets);
  Result twist(float v, float w);
  Result feet(const std::vector<FootTarget> & feet);
  Result profile_command(uint8_t cmd, const std::vector<uint8_t> & data);
  Result set_telemetry(uint16_t hz);
  Result estop();
  Result clear_fault();
  /// Send joint calibration (only the listed joints change). The MCU refuses a real change while
  /// ENABLED (STATE). On success it also replaces the calibration re-applied on reconnect.
  /// InvalidArgument if a joint or the robot name does not match the MCU.
  Result set_calibration(const Calibration & calib);
  /// Read the calibration the MCU is using now (every joint).
  Result get_calibration(Calibration & out);

  // ---- Fire-and-forget commands (for real-time control loops) --------------
  /// Send and return immediately. Errors in the ACK are counted in stats().async_errors and last_async_error().
  bool post_joint_targets(const std::vector<JointTarget> & targets);
  bool post_twist(float v, float w);
  bool post_feet(const std::vector<FootTarget> & feet);
  bool post_profile_command(uint8_t cmd, const std::vector<uint8_t> & data);
  ErrorCode last_async_error() const { return static_cast<ErrorCode>(last_async_error_.load()); }

  // ---- State (cached from telemetry) -------------------------------------
  /// false if no JOINT_STATE has been received since connecting.
  bool joint_states(JointStates & out) const;
  Status status() const;
  std::map<uint8_t, SensorReading> sensors() const;
  LinkStats stats() const;
  /// Age of the latest JOINT_STATE (ms), -1 if none yet.
  double telemetry_age_ms() const;

  // ---- Callbacks (called from the reader thread: keep them fast, do not call blocking commands inside) ----
  void on_joint_states(std::function<void(const JointStates &)> cb);
  void on_status(std::function<void(const Status &)> cb);
  void on_sensor(std::function<void(const SensorReading &)> cb);
  /// true on successful (re)connection, false on connection loss.
  void on_connection(std::function<void(bool)> cb);
  void set_logger(LogFn fn);

private:
  struct Pending;

  Result request(proto::Bytes payload, uint8_t seq, int retries, double * rtt_ms = nullptr,
                 bool require_connected = true, std::shared_ptr<Pending> * reply = nullptr);
  Result handshake();
  Result send_calibration(const Calibration & calib, bool require_connected);
  bool send_frame(const proto::Bytes & payload);
  bool open_port(std::string * err);
  void close_port();
  void reader_loop();
  void supervisor_loop();
  void handle_payload(const uint8_t * p, size_t n);
  uint8_t next_seq() { return static_cast<uint8_t>(seq_.fetch_add(1) + 1); }
  void log(LogLevel lvl, const std::string & msg) const;
  void set_connected(bool c);

  ClientOptions opt_;
  SerialPort port_;
  proto::FrameSplitter splitter_;

  std::atomic<bool> running_{false};
  std::atomic<bool> connected_{false};
  std::atomic<bool> port_ok_{false};
  std::atomic<uint32_t> seq_{0};
  std::atomic<int> last_async_error_{0};
  std::atomic<int64_t> last_tx_ns_{0};

  std::thread reader_;
  std::thread supervisor_;
  mutable std::mutex port_mtx_;  ///< protects opening/closing the port
  std::mutex write_mtx_;         ///< serialises writes
  std::condition_variable port_cv_;
  std::mutex sup_mtx_;
  std::condition_variable sup_cv_;

  mutable std::mutex pending_mtx_;
  std::condition_variable pending_cv_;
  std::map<uint8_t, std::shared_ptr<Pending>> pending_;

  mutable std::mutex state_mtx_;
  RobotInfo info_;
  JointStates joints_;
  bool have_joints_ = false;
  Status status_;
  std::map<uint8_t, SensorReading> sensors_;
  LinkStats stats_;
  Calibration calibration_;  ///< re-applied on every handshake

  mutable std::mutex cb_mtx_;
  std::function<void(const JointStates &)> cb_joints_;
  std::function<void(const Status &)> cb_status_;
  std::function<void(const SensorReading &)> cb_sensor_;
  std::function<void(bool)> cb_conn_;
  LogFn log_;
};

}  // namespace rc_host

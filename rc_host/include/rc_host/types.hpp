// rc_host - companion computer (Raspberry Pi) library that talks to the robot_core firmware.
// Shared data types.
#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

namespace rc_host
{

using Clock = std::chrono::steady_clock;

/// Joint control mode (matches rc_cmd_mode_t on the MCU).
enum class Mode : uint8_t { Position = 0, Velocity = 1, Effort = 2 };

/// Robot state reported by the MCU.
enum class RobotState : uint8_t { Disabled = 0, Enabled = 1, Fault = 2, Unknown = 255 };

/// Fault flags (bitmask) in STATUS.
enum FaultBits : uint16_t {
  FAULT_ESTOP_HW = 1u << 0,
  FAULT_ESTOP_SW = 1u << 1,
  FAULT_CMD_TIMEOUT = 1u << 2,
  FAULT_DRIVER = 1u << 3,
};

/// Error codes. Values 0..-8 match the MCU error codes returned in the ACK; from -100 are host-side errors.
enum class ErrorCode : int {
  Ok = 0,
  Param = -1,
  Range = -2,
  State = -3,
  Hardware = -4,
  Crc = -5,
  Frame = -6,
  Unsupported = -7,
  NoMemory = -8,
  Timeout = -100,          ///< MCU did not reply in time
  NotConnected = -101,     ///< not connected yet or connection lost
  IoError = -102,          ///< error opening/reading/writing the port
  ProtocolMismatch = -103, ///< different protocol versions
  InvalidArgument = -104,  ///< bad host-side argument (e.g. too many joints)
};

const char * to_string(ErrorCode e);
const char * to_string(RobotState s);
const char * to_string(Mode m);
/// Names of the active fault flags, comma-separated ("" if none).
std::string faults_to_string(uint16_t faults);

/// Result of a command.
struct Result
{
  ErrorCode code = ErrorCode::Ok;
  bool ok() const { return code == ErrorCode::Ok; }
  explicit operator bool() const { return ok(); }
  const char * message() const { return to_string(code); }
};

struct JointInfo
{
  uint8_t index = 0;
  std::string name;
  Mode mode = Mode::Position;
  float min = 0.0f;
  float max = 0.0f;
  float max_vel = 0.0f;
};

/// Robot information obtained from GET_INFO at connect time.
struct RobotInfo
{
  uint8_t protocol = 0;
  std::string name;
  std::string profile;
  uint16_t control_hz = 0;
  uint8_t num_sensors = 0;
  std::vector<JointInfo> joints;

  /// Joint index by name, -1 if not found.
  int index_of(const std::string & joint_name) const;
};

struct JointTarget
{
  uint8_t joint = 0;
  Mode mode = Mode::Position;
  float value = 0.0f;
};

/// Calibration of one joint: actuator_value = direction * joint_value + offset.
struct JointCalibration
{
  std::string joint;   ///< joint name as reported by the MCU (GET_INFO)
  int direction = 1;   ///< +1 or -1
  float offset = 0.0f; ///< actuator units (rad or m), applied in POSITION mode
};

/// Contents of a calibration file (see calibration.hpp).
struct Calibration
{
  std::string robot;  ///< MCU robot name the file belongs to; "" = do not check
  std::vector<JointCalibration> joints;
  bool empty() const { return joints.empty(); }
};

/// Foot target (legged profile), in metres, in the leg's own frame.
struct FootTarget
{
  uint8_t leg = 0;
  float x = 0.0f, y = 0.0f, z = 0.0f;
};

struct JointStates
{
  uint32_t mcu_ms = 0;        ///< MCU-side time
  Clock::time_point stamp{};  ///< time the host received it
  std::vector<float> position;
  std::vector<float> velocity;
};

struct Status
{
  bool valid = false;  ///< false until a STATUS has been received
  RobotState state = RobotState::Unknown;
  uint16_t faults = 0;
  uint32_t mcu_rx_ok = 0;
  uint32_t mcu_rx_bad = 0;
  Clock::time_point stamp{};
};

struct SensorReading
{
  uint8_t index = 0;
  uint32_t mcu_ms = 0;
  Clock::time_point stamp{};
  std::vector<float> values;
};

/// Host-side link statistics.
struct LinkStats
{
  uint64_t frames_rx = 0;    ///< valid frames received
  uint64_t frames_bad = 0;   ///< corrupt frames (CRC/COBS/too long)
  uint64_t frames_tx = 0;    ///< frames sent
  uint64_t timeouts = 0;     ///< commands without a reply
  uint64_t async_errors = 0; ///< ACKs reporting an error for fire-and-forget commands (post_*)
  uint64_t reconnects = 0;   ///< number of successful reconnections
  double last_rtt_ms = 0.0;  ///< round-trip time of the most recent replied command
};

enum class LogLevel { Debug, Info, Warn, Error };

}  // namespace rc_host

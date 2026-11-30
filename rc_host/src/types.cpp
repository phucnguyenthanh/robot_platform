#include "rc_host/types.hpp"

namespace rc_host
{

const char * to_string(ErrorCode e)
{
  switch (e) {
    case ErrorCode::Ok: return "OK";
    case ErrorCode::Param: return "PARAM";
    case ErrorCode::Range: return "RANGE";
    case ErrorCode::State: return "STATE";
    case ErrorCode::Hardware: return "HW";
    case ErrorCode::Crc: return "CRC";
    case ErrorCode::Frame: return "FRAME";
    case ErrorCode::Unsupported: return "UNSUPPORTED";
    case ErrorCode::NoMemory: return "NOMEM";
    case ErrorCode::Timeout: return "TIMEOUT";
    case ErrorCode::NotConnected: return "NOT_CONNECTED";
    case ErrorCode::IoError: return "IO_ERROR";
    case ErrorCode::ProtocolMismatch: return "PROTOCOL_MISMATCH";
    case ErrorCode::InvalidArgument: return "INVALID_ARGUMENT";
  }
  return "UNKNOWN";
}

const char * to_string(RobotState s)
{
  switch (s) {
    case RobotState::Disabled: return "DISABLED";
    case RobotState::Enabled: return "ENABLED";
    case RobotState::Fault: return "FAULT";
    case RobotState::Unknown: return "UNKNOWN";
  }
  return "UNKNOWN";
}

const char * to_string(Mode m)
{
  switch (m) {
    case Mode::Position: return "position";
    case Mode::Velocity: return "velocity";
    case Mode::Effort: return "effort";
  }
  return "unknown";
}

std::string faults_to_string(uint16_t f)
{
  static const std::pair<uint16_t, const char *> names[] = {
    {FAULT_ESTOP_HW, "ESTOP_HW"}, {FAULT_ESTOP_SW, "ESTOP_SW"},
    {FAULT_CMD_TIMEOUT, "CMD_TIMEOUT"}, {FAULT_DRIVER, "DRIVER"}};
  std::string out;
  for (const auto & [bit, name] : names) {
    if (f & bit) {
      if (!out.empty()) {
        out += ",";
      }
      out += name;
    }
  }
  return out;
}

int RobotInfo::index_of(const std::string & joint_name) const
{
  for (const auto & j : joints) {
    if (j.name == joint_name) {
      return j.index;
    }
  }
  return -1;
}

}  // namespace rc_host

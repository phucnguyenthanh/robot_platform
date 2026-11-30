// Host-side encoding / decoding of the robot_core protocol (RC-SPEC-04).
// Framing shares the firmware's C code (robot_core/src/rc_protocol.c),
// so host and MCU cannot disagree on CRC/COBS.
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <variant>
#include <vector>

#include "rc_host/types.hpp"

namespace rc_host::proto
{

constexpr uint8_t PROTOCOL_VERSION = 1;
/// Maximum host-side payload/frame size (enough for 255 joints, larger than any MCU config).
constexpr size_t MAX_PAYLOAD = 8 + 255 * 8;
constexpr size_t MAX_FRAME = MAX_PAYLOAD + 2 + (MAX_PAYLOAD + 2) / 254 + 2;

enum MsgType : uint8_t {
  PING = 0x01, ENABLE = 0x02, JOINT_TARGETS = 0x03, PROFILE_CMD = 0x04,
  SET_TELEMETRY = 0x05, ESTOP = 0x06, CLEAR_FAULT = 0x07, GET_INFO = 0x08,
  SET_JOINT_CALIB = 0x09, GET_JOINT_CALIB = 0x0A,
  ACK = 0x80, PONG = 0x81, STATUS = 0x82, JOINT_STATE = 0x83,
  SENSOR_DATA = 0x84, INFO = 0x85, JOINT_INFO = 0x86, JOINT_CALIB = 0x87,
};

/// One SET_JOINT_CALIB entry (joint by MCU index).
struct CalibEntry
{
  uint8_t joint = 0;
  int8_t direction = 1;
  float offset = 0.0f;
};

/// Built-in profile commands.
constexpr uint8_t DIFF_CMD_TWIST = 1;
constexpr uint8_t LEGGED_CMD_FOOT_TARGETS = 1;

using Bytes = std::vector<uint8_t>;

/// payload -> complete on-the-wire frame (COBS(payload + CRC16) + 0x00). Empty on error.
Bytes frame(const Bytes & payload);

// ---- Building host -> MCU payloads ----------------------------------------
Bytes make_ping(uint8_t seq);
Bytes make_enable(uint8_t seq, bool on);
Bytes make_joint_targets(uint8_t seq, const std::vector<JointTarget> & targets);
Bytes make_profile_cmd(uint8_t seq, uint8_t cmd, const Bytes & data);
Bytes make_twist(uint8_t seq, float v, float w);
Bytes make_feet(uint8_t seq, const std::vector<FootTarget> & feet);
Bytes make_set_telemetry(uint8_t seq, uint16_t hz);
Bytes make_simple(uint8_t seq, MsgType type);  ///< ESTOP, CLEAR_FAULT, GET_INFO, GET_JOINT_CALIB
/// Empty if the list is empty/too long, a direction is not ±1, or an offset is not finite.
Bytes make_set_joint_calib(uint8_t seq, const std::vector<CalibEntry> & entries);

// ---- Decoding MCU -> host --------------------------------------------------
struct Ack { uint8_t seq_echo = 0; int8_t err = 0; };
struct Pong { uint8_t protocol = 0; uint32_t uptime_ms = 0; };
struct StatusMsg { uint8_t state = 0; uint16_t faults = 0; uint32_t rx_ok = 0, rx_bad = 0; };
struct JointStateMsg { uint32_t mcu_ms = 0; std::vector<float> position, velocity; };
struct SensorMsg { uint32_t mcu_ms = 0; std::vector<std::pair<uint8_t, std::vector<float>>> sensors; };
struct InfoMsg { uint8_t protocol = 0, num_joints = 0, num_sensors = 0; uint16_t control_hz = 0;
                 std::string name, profile; };
/// JOINT_CALIB: (direction, offset) of every joint, in index order.
struct JointCalibMsg { std::vector<std::pair<int8_t, float>> joints; };

struct Message
{
  uint8_t type = 0;
  uint8_t seq = 0;
  std::variant<std::monostate, Ack, Pong, StatusMsg, JointStateMsg, SensorMsg, InfoMsg, JointInfo, JointCalibMsg>
    body;
};

/// Decode one payload. std::nullopt if short, malformed or of unknown type.
std::optional<Message> parse(const uint8_t * payload, size_t len);

/// Splits a byte stream into valid payloads; resynchronises after corrupt data.
class FrameSplitter
{
public:
  using Handler = std::function<void(const uint8_t * payload, size_t len)>;
  explicit FrameSplitter(size_t max_frame = MAX_FRAME);
  void feed(const uint8_t * data, size_t len, const Handler & on_payload);
  void reset();
  uint64_t bad_frames() const { return bad_; }
  uint64_t good_frames() const { return good_; }

private:
  std::vector<uint8_t> buf_;
  size_t max_frame_;
  bool overflow_ = false;
  uint64_t bad_ = 0;
  uint64_t good_ = 0;
};

}  // namespace rc_host::proto

// TC-HOST-00x: unit tests (no MCU needed).
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

#include "rc/rc_protocol.h"
#include "rc_host/rc_host.hpp"
#include "tc.hpp"

using namespace rc_host;

namespace
{
std::string hex(const proto::Bytes & b)
{
  std::string s;
  char t[3];
  for (uint8_t v : b) {
    std::snprintf(t, sizeof t, "%02x", v);
    s += t;
  }
  return s;
}

/// Builds MCU->host payloads with the firmware's own C writer.
struct CW
{
  uint8_t buf[512];
  rc_writer_t w;
  CW(uint8_t type, uint8_t seq)
  {
    rc_writer_init(&w, buf, sizeof buf);
    rc_w_u8(&w, type);
    rc_w_u8(&w, seq);
  }
};
}  // namespace

TEST_CASE("TC-HOST-001", "Host-built frames byte-identical to the firmware vectors")
{
  // Vectors taken from RC-SPEC-04 §7 (cross-checked against the C firmware)
  CHECK(hex(proto::frame(proto::make_ping(1))) == "0501011f3e00");
  CHECK(hex(proto::frame(proto::make_joint_targets(7, {{0, Mode::Position, 0.5f}, {5, Mode::Position, -1.25f}}))) ==
        "0403070201010101033f05010105a0bf098c00");
  CHECK(hex(proto::frame(proto::make_twist(9, 0.3f, -0.2f))) == "0e0409019a99993ecdcc4cbe623f00");
  proto::Bytes f = proto::frame(proto::make_feet(10, {{2, 0.1f, 0.0f, -0.08f}}));
  CHECK(!f.empty() && f.back() == 0 && std::count(f.begin(), f.end(), 0) == 1);
  uint8_t out[64];
  int n = rc_frame_decode(f.data(), f.size() - 1, out, sizeof out);
  CHECK(n == 2 + 1 + 1 + 13 && out[0] == proto::PROFILE_CMD && out[2] == proto::LEGGED_CMD_FOOT_TARGETS);
}

TEST_CASE("TC-HOST-002", "Decodes every MCU -> host message type, rejects corrupt messages")
{
  {
    CW c(proto::ACK, 7);
    rc_w_u8(&c.w, 7);
    rc_w_u8(&c.w, static_cast<uint8_t>(-3));
    auto m = proto::parse(c.buf, c.w.len);
    CHECK(m && m->seq == 7 && std::get<proto::Ack>(m->body).err == -3);
  }
  {
    CW c(proto::PONG, 1);
    rc_w_u8(&c.w, 1);
    rc_w_u32(&c.w, 123456);
    auto m = proto::parse(c.buf, c.w.len);
    CHECK(m && std::get<proto::Pong>(m->body).uptime_ms == 123456u);
  }
  {
    CW c(proto::STATUS, 2);
    rc_w_u8(&c.w, 2);
    rc_w_u16(&c.w, FAULT_ESTOP_SW | FAULT_DRIVER);
    rc_w_u32(&c.w, 10);
    rc_w_u32(&c.w, 3);
    auto m = proto::parse(c.buf, c.w.len);
    CHECK(m && std::get<proto::StatusMsg>(m->body).faults == (FAULT_ESTOP_SW | FAULT_DRIVER));
    CHECK(faults_to_string(FAULT_ESTOP_SW | FAULT_DRIVER) == "ESTOP_SW,DRIVER");
  }
  {
    CW c(proto::JOINT_STATE, 3);
    rc_w_u32(&c.w, 999);
    rc_w_u8(&c.w, 2);
    rc_w_f32(&c.w, 0.5f);
    rc_w_f32(&c.w, 1.0f);
    rc_w_f32(&c.w, -0.25f);
    rc_w_f32(&c.w, 0.0f);
    auto m = proto::parse(c.buf, c.w.len);
    CHECK(m && std::get<proto::JointStateMsg>(m->body).position.size() == 2);
    CHECK(m && std::get<proto::JointStateMsg>(m->body).position[1] == -0.25f);
    CHECK(!proto::parse(c.buf, c.w.len - 1));  // 1 byte short
  }
  {
    CW c(proto::SENSOR_DATA, 4);
    rc_w_u32(&c.w, 5);
    rc_w_u8(&c.w, 2);
    rc_w_u8(&c.w, 0);
    rc_w_u8(&c.w, 1);
    rc_w_f32(&c.w, 7.5f);
    rc_w_u8(&c.w, 3);
    rc_w_u8(&c.w, 2);
    rc_w_f32(&c.w, 1.0f);
    rc_w_f32(&c.w, 0.0f);
    auto m = proto::parse(c.buf, c.w.len);
    CHECK(m && std::get<proto::SensorMsg>(m->body).sensors.size() == 2);
    CHECK(m && std::get<proto::SensorMsg>(m->body).sensors[1].first == 3);
  }
  {
    CW c(proto::INFO, 5);
    rc_w_u8(&c.w, 1);
    rc_w_u8(&c.w, 18);
    rc_w_u8(&c.w, 2);
    rc_w_u16(&c.w, 50);
    rc_w_str(&c.w, "hexapod");
    rc_w_str(&c.w, "legged");
    auto m = proto::parse(c.buf, c.w.len);
    CHECK(m && std::get<proto::InfoMsg>(m->body).name == "hexapod" &&
          std::get<proto::InfoMsg>(m->body).profile == "legged" &&
          std::get<proto::InfoMsg>(m->body).control_hz == 50);
    CHECK(!proto::parse(c.buf, c.w.len - 3));  // truncated string
  }
  {
    CW c(proto::JOINT_INFO, 5);
    rc_w_u8(&c.w, 2);
    rc_w_u8(&c.w, 1);
    rc_w_f32(&c.w, -1.0f);
    rc_w_f32(&c.w, 2.0f);
    rc_w_f32(&c.w, 3.0f);
    rc_w_str(&c.w, "wheel_left");
    auto m = proto::parse(c.buf, c.w.len);
    CHECK(m && std::get<JointInfo>(m->body).name == "wheel_left" &&
          std::get<JointInfo>(m->body).mode == Mode::Velocity);
  }
  {
    CW c(0x7E, 1);
    CHECK(!proto::parse(c.buf, c.w.len));  // unknown type
    CHECK(!proto::parse(c.buf, 1));        // missing seq
    CHECK(!proto::parse(nullptr, 4));
  }
}

TEST_CASE("TC-HOST-003", "FrameSplitter: byte-by-byte feeding, resynchronisation, overflow protection")
{
  proto::Bytes a = proto::frame(proto::make_ping(1));
  proto::Bytes b = proto::frame(proto::make_enable(2, true));
  proto::Bytes stream;
  stream.insert(stream.end(), a.begin(), a.end());
  const uint8_t junk[] = {0x11, 0x22, 0x33, 0x00, 0x00, 0x00};
  stream.insert(stream.end(), junk, junk + sizeof junk);
  stream.insert(stream.end(), b.begin(), b.end());
  proto::FrameSplitter sp;
  std::vector<proto::Bytes> got;
  for (uint8_t v : stream) {  // one byte at a time
    sp.feed(&v, 1, [&](const uint8_t * p, size_t n) { got.emplace_back(p, p + n); });
  }
  CHECK(got.size() == 2 && sp.bad_frames() == 1 && sp.good_frames() == 2);
  CHECK(got.size() == 2 && got[1] == proto::make_enable(2, true));

  proto::FrameSplitter small(8);  // maximum frame 8 bytes
  proto::Bytes big(20, 0x41);
  big.push_back(0);
  small.feed(big.data(), big.size(), [&](const uint8_t *, size_t) {});
  CHECK(small.bad_frames() == 1);
  small.feed(a.data(), a.size(), [&](const uint8_t *, size_t) {});
  CHECK(small.good_frames() == 1);  // the next frame is still received normally
}

TEST_CASE("TC-HOST-004", "Generate ros2_control config (xacro + YAML) from MCU info")
{
  RobotInfo legs;
  legs.name = "hexapod";
  legs.profile = "legged";
  legs.control_hz = 50;
  for (int i = 0; i < 3; i++) {
    legs.joints.push_back({static_cast<uint8_t>(i), "L1_j" + std::to_string(i), Mode::Position, -1.0f, 1.0f, 3.0f});
  }
  std::string x = make_ros2_control_xacro(legs);
  auto count = [](const std::string & s, const std::string & sub) {
    size_t c = 0;
    for (size_t p = s.find(sub); p != std::string::npos; p = s.find(sub, p + 1)) {
      c++;
    }
    return c;
  };
  CHECK(count(x, "<joint name=") == 3 && count(x, "</joint>") == 3);
  CHECK(count(x, "<command_interface name=\"position\">") == 3);
  CHECK(x.find("robot_core_hardware/RobotCoreSystem") != std::string::npos);
  CHECK(x.find("<xacro:macro name=\"hexapod_ros2_control\"") != std::string::npos);
  CHECK(x.find("<param name=\"telemetry_hz\">50</param>") != std::string::npos);
  CHECK(count(x, "<ros2_control") == 1 && count(x, "</ros2_control>") == 1 && count(x, "<gpio") == 1);
  std::string y = make_controllers_yaml(legs);
  CHECK(y.find("joint_trajectory_controller/JointTrajectoryController") != std::string::npos);
  CHECK(y.find("joints: [\"L1_j0\", \"L1_j1\", \"L1_j2\"]") != std::string::npos);
  CHECK(y.find("update_rate: 50") != std::string::npos);
  CHECK(y.find("diff_drive") == std::string::npos);

  RobotInfo car;
  car.name = "diffbot";
  car.profile = "diff_drive";
  car.control_hz = 200;
  car.joints = {{0, "wheel_left", Mode::Velocity, -1e9f, 1e9f, 28.0f}, {1, "wheel_right", Mode::Velocity, -1e9f, 1e9f, 28.0f}};
  std::string y2 = make_controllers_yaml(car);
  CHECK(y2.find("diff_drive_controller/DiffDriveController") != std::string::npos);
  CHECK(y2.find("left_wheel_names: [\"wheel_left\"]") != std::string::npos);
  CHECK(y2.find("TODO") != std::string::npos);
  CHECK(make_ros2_control_xacro(car).find("<command_interface name=\"velocity\">") != std::string::npos);
}

TEST_CASE("TC-HOST-005", "Command builders reject bad input; error code strings")
{
  CHECK(proto::make_joint_targets(1, {}).empty());
  CHECK(proto::make_joint_targets(1, std::vector<JointTarget>(256)).empty());
  CHECK(proto::make_feet(1, {}).empty());
  CHECK(proto::frame({}).empty());
  CHECK(std::string(to_string(ErrorCode::State)) == "STATE");
  CHECK(std::string(to_string(ErrorCode::Timeout)) == "TIMEOUT");
  CHECK(std::string(to_string(RobotState::Fault)) == "FAULT");
  CHECK(faults_to_string(0).empty());
  RobotInfo ri;
  ri.joints = {{4, "a", Mode::Position, 0, 0, 1}};
  CHECK(ri.index_of("a") == 4 && ri.index_of("b") == -1);
}

TEST_CASE("TC-HOST-006", "Calibration file: parse, errors with line numbers, round trip, protocol")
{
  // Flow and block style, comments, quotes, blank lines
  const std::string text =
    "# header comment\n"
    "robot: \"hexapod\"\n"
    "\n"
    "joints:\n"
    "  L1_coxa:  {direction: 1, offset: 0.05}   # trailing comment\n"
    "  R1_tibia:\n"
    "    direction: -1\n"
    "    offset: -1.5707963\n";
  Calibration c;
  std::string err;
  CHECK(parse_calibration(text, c, &err));
  CHECK(c.robot == "hexapod" && c.joints.size() == 2);
  if (c.joints.size() == 2) {
    CHECK(c.joints[0].joint == "L1_coxa" && c.joints[0].direction == 1);
    CHECK_NEAR(c.joints[0].offset, 0.05, 1e-7);
    CHECK(c.joints[1].joint == "R1_tibia" && c.joints[1].direction == -1);
    CHECK_NEAR(c.joints[1].offset, -1.5707963, 1e-6);
  }

  // Round trip through the writer
  Calibration back;
  CHECK(parse_calibration(format_calibration(c), back, &err));
  CHECK(back.robot == c.robot && back.joints.size() == 2 && back.joints[1].direction == -1 &&
        back.joints[1].offset == c.joints[1].offset);

  // Errors name the line, and leave the output untouched
  auto bad = [&](const std::string & t, int line, const char * what) {
    Calibration x = c;
    std::string e;
    bool ok = !parse_calibration(t, x, &e, "f.yaml") && e.rfind("f.yaml:" + std::to_string(line) + ":", 0) == 0 &&
              e.find(what) != std::string::npos && x.joints.size() == 2;
    if (!ok) {
      std::printf("    unexpected: %s\n", e.c_str());
    }
    return ok;
  };
  CHECK(bad("joints:\n  a: {direction: 2, offset: 0}\n", 2, "1 or -1"));
  CHECK(bad("joints:\n  a: {direction: 1}\n", 2, "both direction and offset"));
  CHECK(bad("joints:\n  a: {direction: 1, offset: x}\n", 2, "must be a number"));
  CHECK(bad("joints:\n  a: {direction: 1, offset: 0}\n  a: {direction: 1, offset: 0}\n", 3, "listed twice"));
  CHECK(bad("joints:\n  a:\n    direction: 1\n    gain: 2\n", 4, "unknown key"));
  CHECK(bad("joints:\n\ta: {direction: 1, offset: 0}\n", 2, "tabs"));
  CHECK(bad("robots: x\n", 1, "unknown key"));
  CHECK(bad("joints:\n  a: 1\n", 2, "expected"));
  CHECK(!load_calibration("/no/such/file.yaml", c, &err) && err.find("cannot read") != std::string::npos);

  // Names -> MCU indices
  RobotInfo info;
  info.name = "hexapod";
  info.joints = {{0, "L1_coxa", Mode::Position, -1, 1, 1}, {1, "R1_tibia", Mode::Position, -3, 0, 1}};
  std::vector<proto::CalibEntry> e;
  CHECK(calibration_entries(c, info, e, &err) && e.size() == 2 && e[1].joint == 1 && e[1].direction == -1);
  Calibration other = c;
  other.robot = "diffbot";
  CHECK(!calibration_entries(other, info, e, &err) && err.find("'diffbot'") != std::string::npos);
  Calibration unknown;
  unknown.joints = {{"nope", 1, 0.0f}};
  CHECK(!calibration_entries(unknown, info, e, &err) && err.find("'nope'") != std::string::npos);

  // Protocol: builder validates, JOINT_CALIB decodes, MCU reply -> named calibration
  CHECK(hex(proto::make_set_joint_calib(7, {{3, -1, 0.5f}})) == "090701" "03ff" "0000003f");
  CHECK(proto::make_set_joint_calib(1, {}).empty());
  CHECK(proto::make_set_joint_calib(1, {{0, 2, 0.0f}}).empty());
  CHECK(proto::make_set_joint_calib(1, {{0, 1, NAN}}).empty());
  CW jc(proto::JOINT_CALIB, 9);
  rc_w_u8(&jc.w, 2);
  rc_w_u8(&jc.w, 1);
  rc_w_f32(&jc.w, 0.25f);
  rc_w_u8(&jc.w, static_cast<uint8_t>(-1));
  rc_w_f32(&jc.w, -1.0f);
  auto m = proto::parse(jc.buf, jc.w.len);
  CHECK(m && m->type == proto::JOINT_CALIB);
  if (m) {
    Calibration mc = calibration_from_mcu(info, std::get<proto::JointCalibMsg>(m->body));
    CHECK(mc.robot == "hexapod" && mc.joints.size() == 2 && mc.joints[1].joint == "R1_tibia" &&
          mc.joints[1].direction == -1 && mc.joints[0].offset == 0.25f);
  }
  CHECK(!proto::parse(jc.buf, jc.w.len - 1));  // truncated
}

#include "rc_host/protocol.hpp"

#include <cmath>

#include "rc/rc_protocol.h"  // C code shared with the firmware (robot_core)

namespace rc_host::proto
{
namespace
{

class Writer
{
public:
  Writer(uint8_t type, uint8_t seq) : buf_(MAX_PAYLOAD)
  {
    rc_writer_init(&w_, buf_.data(), buf_.size());
    rc_w_u8(&w_, type);
    rc_w_u8(&w_, seq);
  }
  void u8(uint8_t v) { rc_w_u8(&w_, v); }
  void u16(uint16_t v) { rc_w_u16(&w_, v); }
  void f32(float v) { rc_w_f32(&w_, v); }
  void bytes(const Bytes & b)
  {
    for (uint8_t v : b) {
      rc_w_u8(&w_, v);
    }
  }
  Bytes done()
  {
    if (w_.err) {
      return {};
    }
    buf_.resize(w_.len);
    return std::move(buf_);
  }

private:
  Bytes buf_;
  rc_writer_t w_{};
};

bool read_str(rc_reader_t & r, std::string & out)
{
  size_t n = rc_r_u8(&r);
  if (r.err || rc_r_remaining(&r) < n) {
    return false;
  }
  out.assign(reinterpret_cast<const char *>(r.buf + r.pos), n);
  r.pos += n;
  return true;
}

}  // namespace

Bytes frame(const Bytes & payload)
{
  if (payload.empty() || payload.size() > MAX_PAYLOAD) {
    return {};
  }
  Bytes out(MAX_FRAME);
  size_t n = rc_frame_encode(payload.data(), payload.size(), out.data(), out.size());
  out.resize(n);
  return out;
}

Bytes make_ping(uint8_t seq) { return Writer(PING, seq).done(); }

Bytes make_enable(uint8_t seq, bool on)
{
  Writer w(ENABLE, seq);
  w.u8(on ? 1 : 0);
  return w.done();
}

Bytes make_joint_targets(uint8_t seq, const std::vector<JointTarget> & targets)
{
  if (targets.empty() || targets.size() > 255) {
    return {};
  }
  Writer w(JOINT_TARGETS, seq);
  w.u8(static_cast<uint8_t>(targets.size()));
  for (const auto & t : targets) {
    w.u8(t.joint);
    w.u8(static_cast<uint8_t>(t.mode));
    w.f32(t.value);
  }
  return w.done();
}

Bytes make_profile_cmd(uint8_t seq, uint8_t cmd, const Bytes & data)
{
  Writer w(PROFILE_CMD, seq);
  w.u8(cmd);
  w.bytes(data);
  return w.done();
}

Bytes make_twist(uint8_t seq, float v, float wz)
{
  Writer w(PROFILE_CMD, seq);
  w.u8(DIFF_CMD_TWIST);
  w.f32(v);
  w.f32(wz);
  return w.done();
}

Bytes make_feet(uint8_t seq, const std::vector<FootTarget> & feet)
{
  if (feet.empty() || feet.size() > 255) {
    return {};
  }
  Writer w(PROFILE_CMD, seq);
  w.u8(LEGGED_CMD_FOOT_TARGETS);
  w.u8(static_cast<uint8_t>(feet.size()));
  for (const auto & f : feet) {
    w.u8(f.leg);
    w.f32(f.x);
    w.f32(f.y);
    w.f32(f.z);
  }
  return w.done();
}

Bytes make_set_telemetry(uint8_t seq, uint16_t hz)
{
  Writer w(SET_TELEMETRY, seq);
  w.u16(hz);
  return w.done();
}

Bytes make_simple(uint8_t seq, MsgType type) { return Writer(type, seq).done(); }

Bytes make_set_joint_calib(uint8_t seq, const std::vector<CalibEntry> & entries)
{
  if (entries.empty() || entries.size() > 255) {
    return {};
  }
  Writer w(SET_JOINT_CALIB, seq);
  w.u8(static_cast<uint8_t>(entries.size()));
  for (const auto & e : entries) {
    if ((e.direction != 1 && e.direction != -1) || !std::isfinite(e.offset)) {
      return {};
    }
    w.u8(e.joint);
    w.u8(static_cast<uint8_t>(e.direction));
    w.f32(e.offset);
  }
  return w.done();
}

std::optional<Message> parse(const uint8_t * p, size_t len)
{
  if (!p) {
    return std::nullopt;
  }
  rc_reader_t r;
  rc_reader_init(&r, p, len);
  Message m;
  m.type = rc_r_u8(&r);
  m.seq = rc_r_u8(&r);
  if (r.err) {
    return std::nullopt;
  }
  switch (m.type) {
    case ACK: {
      Ack a;
      a.seq_echo = rc_r_u8(&r);
      a.err = static_cast<int8_t>(rc_r_u8(&r));
      m.body = a;
      break;
    }
    case PONG: {
      Pong pg;
      pg.protocol = rc_r_u8(&r);
      pg.uptime_ms = rc_r_u32(&r);
      m.body = pg;
      break;
    }
    case STATUS: {
      StatusMsg s;
      s.state = rc_r_u8(&r);
      s.faults = rc_r_u16(&r);
      s.rx_ok = rc_r_u32(&r);
      s.rx_bad = rc_r_u32(&r);
      m.body = s;
      break;
    }
    case JOINT_STATE: {
      JointStateMsg js;
      js.mcu_ms = rc_r_u32(&r);
      size_t n = rc_r_u8(&r);
      if (r.err || rc_r_remaining(&r) != n * 8) {
        return std::nullopt;
      }
      js.position.resize(n);
      js.velocity.resize(n);
      for (size_t i = 0; i < n; i++) {
        js.position[i] = rc_r_f32(&r);
        js.velocity[i] = rc_r_f32(&r);
      }
      m.body = std::move(js);
      break;
    }
    case SENSOR_DATA: {
      SensorMsg sm;
      sm.mcu_ms = rc_r_u32(&r);
      size_t n = rc_r_u8(&r);
      for (size_t i = 0; i < n && !r.err; i++) {
        uint8_t idx = rc_r_u8(&r);
        size_t k = rc_r_u8(&r);
        if (r.err || rc_r_remaining(&r) < k * 4) {
          return std::nullopt;
        }
        std::vector<float> vals(k);
        for (size_t j = 0; j < k; j++) {
          vals[j] = rc_r_f32(&r);
        }
        sm.sensors.emplace_back(idx, std::move(vals));
      }
      m.body = std::move(sm);
      break;
    }
    case INFO: {
      InfoMsg in;
      in.protocol = rc_r_u8(&r);
      in.num_joints = rc_r_u8(&r);
      in.num_sensors = rc_r_u8(&r);
      in.control_hz = rc_r_u16(&r);
      if (!read_str(r, in.name) || !read_str(r, in.profile)) {
        return std::nullopt;
      }
      m.body = std::move(in);
      break;
    }
    case JOINT_INFO: {
      JointInfo ji;
      ji.index = rc_r_u8(&r);
      uint8_t mode = rc_r_u8(&r);
      ji.mode = static_cast<Mode>(mode > 2 ? 0 : mode);
      ji.min = rc_r_f32(&r);
      ji.max = rc_r_f32(&r);
      ji.max_vel = rc_r_f32(&r);
      if (!read_str(r, ji.name)) {
        return std::nullopt;
      }
      m.body = std::move(ji);
      break;
    }
    case JOINT_CALIB: {
      JointCalibMsg jc;
      size_t n = rc_r_u8(&r);
      if (r.err || rc_r_remaining(&r) != n * 5) {
        return std::nullopt;
      }
      for (size_t i = 0; i < n; i++) {
        int8_t d = static_cast<int8_t>(rc_r_u8(&r));
        jc.joints.emplace_back(d, rc_r_f32(&r));
      }
      m.body = std::move(jc);
      break;
    }
    default:
      return std::nullopt;
  }
  if (r.err) {
    return std::nullopt;
  }
  return m;
}

FrameSplitter::FrameSplitter(size_t max_frame) : max_frame_(max_frame) { buf_.reserve(max_frame); }

void FrameSplitter::reset()
{
  buf_.clear();
  overflow_ = false;
}

void FrameSplitter::feed(const uint8_t * data, size_t len, const Handler & on_payload)
{
  for (size_t i = 0; i < len; i++) {
    uint8_t b = data[i];
    if (b != 0) {
      if (buf_.size() < max_frame_) {
        buf_.push_back(b);
      } else {
        overflow_ = true;
      }
      continue;
    }
    if (overflow_) {
      bad_++;
    } else if (!buf_.empty()) {
      int n = rc_frame_decode(buf_.data(), buf_.size(), buf_.data(), buf_.size());
      if (n > 0) {
        good_++;
        on_payload(buf_.data(), static_cast<size_t>(n));
      } else {
        bad_++;
      }
    }
    buf_.clear();
    overflow_ = false;
  }
}

}  // namespace rc_host::proto

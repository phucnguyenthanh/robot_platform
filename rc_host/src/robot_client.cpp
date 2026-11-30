#include "rc_host/robot_client.hpp"

#include <algorithm>
#include <cstdio>

#include "rc_host/realtime.hpp"

namespace rc_host
{

using namespace std::chrono_literals;

/// A command waiting for a reply.
struct RobotClient::Pending
{
  uint8_t expect = proto::ACK;  // ACK, PONG, INFO or JOINT_CALIB
  bool done = false;
  int8_t err = 0;
  proto::Pong pong;
  bool have_info = false;
  proto::InfoMsg info;
  std::vector<JointInfo> joints;
  proto::JointCalibMsg calib;
};

namespace
{
int64_t now_ns()
{
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}
}  // namespace

RobotClient::RobotClient(ClientOptions options) : opt_(std::move(options)), calibration_(opt_.calibration) {}

RobotClient::~RobotClient() { disconnect(); }

void RobotClient::log(LogLevel lvl, const std::string & msg) const
{
  LogFn fn;
  {
    std::lock_guard<std::mutex> lk(cb_mtx_);
    fn = log_;
  }
  if (fn) {
    fn(lvl, msg);
  } else if (lvl >= LogLevel::Warn) {
    std::fprintf(stderr, "[rc_host] %s\n", msg.c_str());
  }
}

void RobotClient::set_connected(bool c)
{
  if (connected_.exchange(c) == c) {
    return;
  }
  if (!c) {
    std::lock_guard<std::mutex> lk(state_mtx_);
    have_joints_ = false;
    status_.valid = false;
  }
  std::function<void(bool)> cb;
  {
    std::lock_guard<std::mutex> lk(cb_mtx_);
    cb = cb_conn_;
  }
  if (cb) {
    cb(c);
  }
}

// ---------------------------------------------------------------------------
// Port
// ---------------------------------------------------------------------------
bool RobotClient::open_port(std::string * err)
{
  std::scoped_lock lk(write_mtx_, port_mtx_);
  if (!port_.open(opt_.device, opt_.baud, err)) {
    return false;
  }
  splitter_.reset();
  port_ok_ = true;
  port_cv_.notify_all();
  return true;
}

void RobotClient::close_port()
{
  {
    std::scoped_lock lk(write_mtx_, port_mtx_);
    port_.close();
    port_ok_ = false;
  }
  pending_cv_.notify_all();  // waiting commands will see port_ok_ = false
}

bool RobotClient::send_frame(const proto::Bytes & payload)
{
  if (payload.empty()) {
    return false;
  }
  proto::Bytes f = proto::frame(payload);
  if (f.empty()) {
    return false;
  }
  std::lock_guard<std::mutex> lk(write_mtx_);
  if (!port_ok_ || !port_.write_all(f.data(), f.size(), 50)) {
    return false;
  }
  last_tx_ns_ = now_ns();
  std::lock_guard<std::mutex> sl(state_mtx_);
  stats_.frames_tx++;
  return true;
}

// ---------------------------------------------------------------------------
// Connection
// ---------------------------------------------------------------------------
Result RobotClient::connect()
{
  if (running_) {
    return connected_ ? Result{} : Result{ErrorCode::NotConnected};
  }
  std::string err;
  if (!open_port(&err)) {
    log(LogLevel::Error, err);
    return {ErrorCode::IoError};
  }
  running_ = true;
  reader_ = std::thread([this] { reader_loop(); });
  Result r = handshake();
  if (!r) {
    log(LogLevel::Error, std::string("handshake with the MCU failed: ") + r.message());
    disconnect();
    return r;
  }
  set_connected(true);
  supervisor_ = std::thread([this] { supervisor_loop(); });
  return {};
}

void RobotClient::disconnect()
{
  bool was_running = running_.exchange(false);
  port_cv_.notify_all();
  sup_cv_.notify_all();
  pending_cv_.notify_all();
  if (reader_.joinable()) {
    reader_.join();
  }
  if (supervisor_.joinable()) {
    supervisor_.join();
  }
  if (was_running) {
    close_port();
  }
  set_connected(false);
}

Result RobotClient::handshake()
{
  {
    // A single 0x00 byte flushes any garbage left in the MCU receiver (RC-SPEC-04 §2.3)
    const uint8_t zero = 0;
    std::lock_guard<std::mutex> lk(write_mtx_);
    if (!port_ok_ || !port_.write_all(&zero, 1, 50)) {
      return {ErrorCode::IoError};
    }
  }

  // PING: check that an MCU is present and its protocol version
  auto p = std::make_shared<Pending>();
  p->expect = proto::PONG;
  uint8_t seq = next_seq();
  Result r;
  for (int attempt = 0; attempt <= opt_.retries; attempt++) {
    {
      std::lock_guard<std::mutex> lk(pending_mtx_);
      *p = Pending{};
      p->expect = proto::PONG;
      pending_[seq] = p;
    }
    send_frame(proto::make_ping(seq));
    std::unique_lock<std::mutex> lk(pending_mtx_);
    pending_cv_.wait_for(lk, std::chrono::milliseconds(opt_.request_timeout_ms),
                         [&] { return p->done || !port_ok_ || !running_; });
    pending_.erase(seq);
    r = p->done ? Result{} : Result{ErrorCode::Timeout};
    if (p->done || !port_ok_) {
      break;
    }
  }
  if (!r) {
    return r;
  }
  if (p->pong.protocol != proto::PROTOCOL_VERSION) {
    log(LogLevel::Error, "MCU uses protocol v" + std::to_string(p->pong.protocol) + ", host uses v" +
                           std::to_string(proto::PROTOCOL_VERSION));
    return {ErrorCode::ProtocolMismatch};
  }

  // GET_INFO: INFO + n JOINT_INFO
  seq = next_seq();
  auto q = std::make_shared<Pending>();
  q->expect = proto::INFO;
  {
    std::lock_guard<std::mutex> lk(pending_mtx_);
    pending_[seq] = q;
  }
  send_frame(proto::make_simple(seq, proto::GET_INFO));
  {
    std::unique_lock<std::mutex> lk(pending_mtx_);
    pending_cv_.wait_for(lk, std::chrono::milliseconds(opt_.request_timeout_ms * (opt_.retries + 1)),
                         [&] { return q->done || !port_ok_ || !running_; });
    pending_.erase(seq);
    if (!q->done) {
      return {port_ok_ ? ErrorCode::Timeout : ErrorCode::NotConnected};
    }
  }
  RobotInfo info;
  info.protocol = q->info.protocol;
  info.name = q->info.name;
  info.profile = q->info.profile;
  info.control_hz = q->info.control_hz;
  info.num_sensors = q->info.num_sensors;
  info.joints = q->joints;
  std::sort(info.joints.begin(), info.joints.end(),
            [](const JointInfo & a, const JointInfo & b) { return a.index < b.index; });
  Calibration calib;
  {
    std::lock_guard<std::mutex> lk(state_mtx_);
    info_ = std::move(info);
    calib = calibration_;
  }
  // Calibration before telemetry: the first JOINT_STATE the application sees already uses it.
  if (!calib.empty()) {
    Result c = send_calibration(calib, false);
    if (!c) {
      return c;
    }
    log(LogLevel::Info, "applied joint calibration (" + std::to_string(calib.joints.size()) + " joints)");
  }
  if (opt_.telemetry_hz >= 0) {
    Result t = set_telemetry(static_cast<uint16_t>(opt_.telemetry_hz));
    if (!t) {
      log(LogLevel::Warn, std::string("could not set the telemetry rate: ") + t.message());
    }
  }
  return {};
}

// ---------------------------------------------------------------------------
// Commands
// ---------------------------------------------------------------------------
Result RobotClient::request(proto::Bytes payload, uint8_t seq, int retries, double * rtt_ms,
                            bool require_connected, std::shared_ptr<Pending> * reply)
{
  if (payload.empty()) {
    return {ErrorCode::InvalidArgument};
  }
  if ((require_connected && !connected_) || !port_ok_) {
    return {ErrorCode::NotConnected};
  }
  const uint8_t expect = payload[0] == proto::PING              ? proto::PONG
                         : payload[0] == proto::GET_JOINT_CALIB ? proto::JOINT_CALIB
                                                                : proto::ACK;
  for (int attempt = 0; attempt <= retries; attempt++) {
    auto p = std::make_shared<Pending>();
    p->expect = expect;
    {
      std::lock_guard<std::mutex> lk(pending_mtx_);
      pending_[seq] = p;
    }
    auto t0 = Clock::now();
    if (!send_frame(payload)) {
      std::lock_guard<std::mutex> lk(pending_mtx_);
      pending_.erase(seq);
      return {port_ok_ ? ErrorCode::IoError : ErrorCode::NotConnected};
    }
    bool done;
    {
      std::unique_lock<std::mutex> lk(pending_mtx_);
      done = pending_cv_.wait_for(lk, std::chrono::milliseconds(opt_.request_timeout_ms),
                                  [&] { return p->done || !port_ok_ || !running_; }) && p->done;
      pending_.erase(seq);
    }
    if (done) {
      double rtt = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
      {
        std::lock_guard<std::mutex> lk(state_mtx_);
        stats_.last_rtt_ms = rtt;
      }
      if (rtt_ms) {
        *rtt_ms = rtt;
      }
      if (reply) {
        *reply = p;
      }
      return {static_cast<ErrorCode>(p->err)};
    }
    if (!port_ok_ || !running_) {
      return {ErrorCode::NotConnected};
    }
    std::lock_guard<std::mutex> lk(state_mtx_);
    stats_.timeouts++;
  }
  return {ErrorCode::Timeout};
}

// Commands that are safe to repeat (idempotent) are resent on timeout; motion commands are not,
// because resending a stale target late can be more dangerous than reporting an error to the application.
Result RobotClient::ping(double * rtt_ms)
{
  uint8_t s = next_seq();
  return request(proto::make_ping(s), s, opt_.retries, rtt_ms);
}
Result RobotClient::enable(bool on)
{
  uint8_t s = next_seq();
  return request(proto::make_enable(s, on), s, opt_.retries);
}
Result RobotClient::set_joint_targets(const std::vector<JointTarget> & t)
{
  uint8_t s = next_seq();
  return request(proto::make_joint_targets(s, t), s, 0);
}
Result RobotClient::twist(float v, float w)
{
  uint8_t s = next_seq();
  return request(proto::make_twist(s, v, w), s, 0);
}
Result RobotClient::feet(const std::vector<FootTarget> & f)
{
  uint8_t s = next_seq();
  return request(proto::make_feet(s, f), s, 0);
}
Result RobotClient::profile_command(uint8_t cmd, const std::vector<uint8_t> & data)
{
  uint8_t s = next_seq();
  return request(proto::make_profile_cmd(s, cmd, data), s, 0);
}
Result RobotClient::set_telemetry(uint16_t hz)
{
  uint8_t s = next_seq();
  // callable even during the handshake (connected_ not yet set)
  return request(proto::make_set_telemetry(s, hz), s, opt_.retries, nullptr, false);
}
Result RobotClient::estop()
{
  uint8_t s = next_seq();
  return request(proto::make_simple(s, proto::ESTOP), s, opt_.retries);
}
Result RobotClient::clear_fault()
{
  uint8_t s = next_seq();
  return request(proto::make_simple(s, proto::CLEAR_FAULT), s, opt_.retries);
}

Result RobotClient::send_calibration(const Calibration & calib, bool require_connected)
{
  std::vector<proto::CalibEntry> entries;
  std::string err;
  if (!calibration_entries(calib, info(), entries, &err)) {
    log(LogLevel::Error, err);
    return {ErrorCode::InvalidArgument};
  }
  if (entries.empty()) {
    return {};
  }
  uint8_t s = next_seq();
  // Idempotent (absolute values), so it is safe to resend on timeout.
  Result r = request(proto::make_set_joint_calib(s, entries), s, opt_.retries, nullptr, require_connected);
  if (r.code == ErrorCode::State) {
    log(LogLevel::Error, "MCU refused the joint calibration while ENABLED: disable the robot first");
  } else if (r.code == ErrorCode::Unsupported) {
    log(LogLevel::Error, "MCU firmware does not support joint calibration: update robot_core");
  }
  return r;
}

Result RobotClient::set_calibration(const Calibration & calib)
{
  Result r = send_calibration(calib, true);
  if (r) {
    std::lock_guard<std::mutex> lk(state_mtx_);
    // Merge: joints listed now replace earlier entries, the others keep theirs.
    for (const auto & j : calib.joints) {
      auto it = std::find_if(calibration_.joints.begin(), calibration_.joints.end(),
                             [&](const JointCalibration & e) { return e.joint == j.joint; });
      if (it != calibration_.joints.end()) {
        *it = j;
      } else {
        calibration_.joints.push_back(j);
      }
    }
  }
  return r;
}

Result RobotClient::get_calibration(Calibration & out)
{
  uint8_t s = next_seq();
  std::shared_ptr<Pending> p;
  Result r = request(proto::make_simple(s, proto::GET_JOINT_CALIB), s, opt_.retries, nullptr, true, &p);
  if (r && p) {
    out = calibration_from_mcu(info(), p->calib);
  }
  return r;
}

bool RobotClient::post_joint_targets(const std::vector<JointTarget> & t)
{
  return connected_ && send_frame(proto::make_joint_targets(next_seq(), t));
}
bool RobotClient::post_twist(float v, float w)
{
  return connected_ && send_frame(proto::make_twist(next_seq(), v, w));
}
bool RobotClient::post_feet(const std::vector<FootTarget> & f)
{
  return connected_ && send_frame(proto::make_feet(next_seq(), f));
}
bool RobotClient::post_profile_command(uint8_t cmd, const std::vector<uint8_t> & data)
{
  return connected_ && send_frame(proto::make_profile_cmd(next_seq(), cmd, data));
}

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------
RobotInfo RobotClient::info() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return info_;
}

bool RobotClient::joint_states(JointStates & out) const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  if (!have_joints_) {
    return false;
  }
  out = joints_;
  return true;
}

Status RobotClient::status() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return status_;
}

std::map<uint8_t, SensorReading> RobotClient::sensors() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return sensors_;
}

LinkStats RobotClient::stats() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  return stats_;
}

double RobotClient::telemetry_age_ms() const
{
  std::lock_guard<std::mutex> lk(state_mtx_);
  if (!have_joints_) {
    return -1.0;
  }
  return std::chrono::duration<double, std::milli>(Clock::now() - joints_.stamp).count();
}

void RobotClient::on_joint_states(std::function<void(const JointStates &)> cb)
{
  std::lock_guard<std::mutex> lk(cb_mtx_);
  cb_joints_ = std::move(cb);
}
void RobotClient::on_status(std::function<void(const Status &)> cb)
{
  std::lock_guard<std::mutex> lk(cb_mtx_);
  cb_status_ = std::move(cb);
}
void RobotClient::on_sensor(std::function<void(const SensorReading &)> cb)
{
  std::lock_guard<std::mutex> lk(cb_mtx_);
  cb_sensor_ = std::move(cb);
}
void RobotClient::on_connection(std::function<void(bool)> cb)
{
  std::lock_guard<std::mutex> lk(cb_mtx_);
  cb_conn_ = std::move(cb);
}
void RobotClient::set_logger(LogFn fn)
{
  std::lock_guard<std::mutex> lk(cb_mtx_);
  log_ = std::move(fn);
}

// ---------------------------------------------------------------------------
// Threads
// ---------------------------------------------------------------------------
void RobotClient::handle_payload(const uint8_t * p, size_t n)
{
  auto msg = proto::parse(p, n);
  if (!msg) {
    return;
  }
  const auto now = Clock::now();
  switch (msg->type) {
    case proto::ACK:
    case proto::PONG:
    case proto::INFO:
    case proto::JOINT_INFO:
    case proto::JOINT_CALIB: {
      std::lock_guard<std::mutex> lk(pending_mtx_);
      auto it = pending_.find(msg->seq);
      if (it == pending_.end()) {
        if (msg->type == proto::ACK) {  // reply to a post_* command
          const auto & a = std::get<proto::Ack>(msg->body);
          if (a.err != 0) {
            last_async_error_ = a.err;
            std::lock_guard<std::mutex> sl(state_mtx_);
            stats_.async_errors++;
          }
        }
        return;
      }
      Pending & pd = *it->second;
      if (msg->type == proto::ACK && pd.expect == proto::ACK) {
        pd.err = std::get<proto::Ack>(msg->body).err;
        pd.done = true;
      } else if (msg->type == proto::PONG && pd.expect == proto::PONG) {
        pd.pong = std::get<proto::Pong>(msg->body);
        pd.done = true;
      } else if (msg->type == proto::INFO && pd.expect == proto::INFO) {
        pd.info = std::get<proto::InfoMsg>(msg->body);
        pd.have_info = true;
        pd.done = pd.info.num_joints == 0;
      } else if (msg->type == proto::JOINT_INFO && pd.expect == proto::INFO) {
        pd.joints.push_back(std::get<JointInfo>(msg->body));
        pd.done = pd.have_info && pd.joints.size() >= pd.info.num_joints;
      } else if (msg->type == proto::JOINT_CALIB && pd.expect == proto::JOINT_CALIB) {
        pd.calib = std::get<proto::JointCalibMsg>(msg->body);
        pd.done = true;
      }
      if (pd.done) {
        pending_cv_.notify_all();
      }
      return;
    }
    case proto::STATUS: {
      const auto & s = std::get<proto::StatusMsg>(msg->body);
      Status st;
      st.valid = true;
      st.state = s.state <= 2 ? static_cast<RobotState>(s.state) : RobotState::Unknown;
      st.faults = s.faults;
      st.mcu_rx_ok = s.rx_ok;
      st.mcu_rx_bad = s.rx_bad;
      st.stamp = now;
      {
        std::lock_guard<std::mutex> lk(state_mtx_);
        status_ = st;
      }
      std::function<void(const Status &)> cb;
      {
        std::lock_guard<std::mutex> lk(cb_mtx_);
        cb = cb_status_;
      }
      if (cb) {
        cb(st);
      }
      return;
    }
    case proto::JOINT_STATE: {
      auto & j = std::get<proto::JointStateMsg>(msg->body);
      JointStates js;
      js.mcu_ms = j.mcu_ms;
      js.stamp = now;
      js.position = std::move(j.position);
      js.velocity = std::move(j.velocity);
      {
        std::lock_guard<std::mutex> lk(state_mtx_);
        joints_ = js;
        have_joints_ = true;
      }
      std::function<void(const JointStates &)> cb;
      {
        std::lock_guard<std::mutex> lk(cb_mtx_);
        cb = cb_joints_;
      }
      if (cb) {
        cb(js);
      }
      return;
    }
    case proto::SENSOR_DATA: {
      auto & sm = std::get<proto::SensorMsg>(msg->body);
      std::function<void(const SensorReading &)> cb;
      {
        std::lock_guard<std::mutex> lk(cb_mtx_);
        cb = cb_sensor_;
      }
      for (auto & [idx, vals] : sm.sensors) {
        SensorReading r;
        r.index = idx;
        r.mcu_ms = sm.mcu_ms;
        r.stamp = now;
        r.values = std::move(vals);
        {
          std::lock_guard<std::mutex> lk(state_mtx_);
          sensors_[idx] = r;
        }
        if (cb) {
          cb(r);
        }
      }
      return;
    }
    default:
      return;
  }
}

void RobotClient::reader_loop()
{
  std::string err;
  if (opt_.rt_priority > 0 && !rt::set_thread_realtime(opt_.rt_priority, &err)) {
    log(LogLevel::Warn, "reader thread could not run in realtime (" + err + ")");
  }
  if (opt_.cpu >= 0 && !rt::set_thread_affinity(opt_.cpu, &err)) {
    log(LogLevel::Warn, "could not pin CPU (" + err + ")");
  }
  uint8_t buf[512];
  while (running_) {
    if (!port_ok_) {
      std::unique_lock<std::mutex> lk(port_mtx_);
      port_cv_.wait_for(lk, 50ms, [&] { return port_ok_ || !running_; });
      continue;
    }
    long n = port_.read(buf, sizeof buf, 50);
    if (n > 0) {
      splitter_.feed(buf, static_cast<size_t>(n),
                     [this](const uint8_t * p, size_t len) { handle_payload(p, len); });
      std::lock_guard<std::mutex> lk(state_mtx_);
      stats_.frames_rx = splitter_.good_frames();
      stats_.frames_bad = splitter_.bad_frames();
    } else if (n < 0 && running_) {
      log(LogLevel::Warn, "lost connection to the MCU (" + opt_.device + ")");
      close_port();
      set_connected(false);
      sup_cv_.notify_all();
    }
  }
}

void RobotClient::supervisor_loop()
{
  auto last_attempt = Clock::now();
  const auto tick = std::chrono::milliseconds(
    opt_.heartbeat_ms > 0 ? std::min(opt_.heartbeat_ms, 50) : 50);
  while (running_) {
    {
      std::unique_lock<std::mutex> lk(sup_mtx_);
      sup_cv_.wait_for(lk, tick);
    }
    if (!running_) {
      break;
    }
    if (!port_ok_) {
      if (!opt_.auto_reconnect ||
          Clock::now() - last_attempt < std::chrono::milliseconds(opt_.reconnect_interval_ms)) {
        continue;
      }
      last_attempt = Clock::now();
      std::string err;
      if (!open_port(&err)) {
        log(LogLevel::Debug, "reconnect attempt: " + err);
        continue;
      }
      Result r = handshake();
      if (!r) {
        log(LogLevel::Warn, std::string("reconnect: handshake failed (") + r.message() + ")");
        close_port();
        continue;
      }
      {
        std::lock_guard<std::mutex> lk(state_mtx_);
        stats_.reconnects++;
      }
      log(LogLevel::Info, "reconnected to the MCU");
      set_connected(true);
      continue;
    }
    if (opt_.heartbeat_ms > 0 && connected_ &&
        now_ns() - last_tx_ns_.load() >= int64_t(opt_.heartbeat_ms) * 1000000) {
      send_frame(proto::make_ping(next_seq()));  // nobody waits for the PONG: ignore it
    }
  }
}

}  // namespace rc_host

// TC-HOST-01x..04x: RobotClient integration tests against the virtual MCU (rc_sim, built from the
// robot_core firmware) and against a "fake MCU" that the test plays itself over a pty.
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/wait.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <thread>

#include "rc/rc_protocol.h"
#include "rc_host/rc_host.hpp"
#include "tc.hpp"

using namespace rc_host;
using namespace std::chrono_literals;

namespace
{

/// Runs the virtual MCU in a child process, takes the pty path from the first line of stdout.
class SimProcess
{
public:
  explicit SimProcess(const std::string & robot) { start(robot); }
  ~SimProcess() { stop(); }
  bool start(const std::string & robot)
  {
    int fds[2];
    if (pipe(fds) != 0) {
      return false;
    }
    pid_ = fork();
    if (pid_ == 0) {
      dup2(fds[1], STDOUT_FILENO);
      int nul = open("/dev/null", O_WRONLY);
      dup2(nul, STDERR_FILENO);
      close(fds[0]);
      execl(tc::sim_path.c_str(), tc::sim_path.c_str(), robot.c_str(), static_cast<char *>(nullptr));
      _exit(127);
    }
    close(fds[1]);
    pollfd p{fds[0], POLLIN, 0};
    std::string line;
    char c;
    while (poll(&p, 1, 3000) > 0 && read(fds[0], &c, 1) == 1 && c != '\n') {
      line += c;
    }
    close(fds[0]);
    path_ = line;
    return !path_.empty();
  }
  void stop()
  {
    if (pid_ > 0) {
      kill(pid_, SIGTERM);
      waitpid(pid_, nullptr, 0);
      pid_ = -1;
    }
  }
  const std::string & pty() const { return path_; }

private:
  pid_t pid_ = -1;
  std::string path_;
};

/// A pty pair whose master end the test holds, to play a fake MCU (silent, sending garbage, wrong version...).
class FakePty
{
public:
  FakePty()
  {
    master_ = posix_openpt(O_RDWR | O_NOCTTY);
    grantpt(master_);
    unlockpt(master_);
    path_ = ptsname(master_);
    keep_ = open(path_.c_str(), O_RDWR | O_NOCTTY);
    termios t{};
    tcgetattr(keep_, &t);
    cfmakeraw(&t);
    tcsetattr(keep_, TCSANOW, &t);
    fcntl(master_, F_SETFL, fcntl(master_, F_GETFL) | O_NONBLOCK);
  }
  ~FakePty()
  {
    close(keep_);
    close(master_);
  }
  int master() const { return master_; }
  const std::string & path() const { return path_; }

private:
  int master_ = -1, keep_ = -1;
  std::string path_;
};

ClientOptions opts(const std::string & dev)
{
  ClientOptions o;
  o.device = dev;
  o.baud = 921600;
  o.request_timeout_ms = 200;
  return o;
}

template <typename F>
bool wait_until(F cond, std::chrono::milliseconds limit)
{
  auto end = Clock::now() + limit;
  while (Clock::now() < end) {
    if (cond()) {
      return true;
    }
    std::this_thread::sleep_for(5ms);
  }
  return cond();
}

void leg_ik(float x, float y, float z, float & c, float & f, float & t)
{
  const float l1 = 0.03f, l2 = 0.06f, l3 = 0.09f;
  c = std::atan2(y, x);
  float rr = std::hypot(x, y) - l1;
  float d2 = rr * rr + z * z, d = std::sqrt(d2);
  f = std::atan2(z, rr) + std::acos((l2 * l2 + d2 - l3 * l3) / (2 * l2 * d));
  t = std::acos((l2 * l2 + l3 * l3 - d2) / (2 * l2 * l3)) - static_cast<float>(M_PI);
}

int run(const std::string & cmd)
{
  int rc = std::system((cmd + " > /tmp/rc_ctl_test.out 2>&1").c_str());
  return WIFEXITED(rc) ? WEXITSTATUS(rc) : -1;
}

}  // namespace

// ---------------------------------------------------------------------------
TEST_CASE("TC-HOST-010", "Connect, handshake and read the hexapod info")
{
  SimProcess sim("hexapod");
  CHECK(!sim.pty().empty());
  RobotClient bot(opts(sim.pty()));
  CHECK(bot.connect().ok());
  CHECK(bot.connected());
  RobotInfo i = bot.info();
  CHECK(i.name == "hexapod" && i.profile == "legged" && i.protocol == 1 && i.control_hz == 50);
  CHECK(i.joints.size() == 18 && i.num_sensors == 2);
  CHECK(i.index_of("L1_tibia") == 2 && i.index_of("R3_tibia") == 17 && i.index_of("x") == -1);
  CHECK(i.joints.size() == 18 && i.joints[2].min == -2.6f && i.joints[2].max == -0.3f);
}

TEST_CASE("TC-HOST-011", "PING: 100 successes, with round-trip time and statistics")
{
  SimProcess sim("hexapod");
  RobotClient bot(opts(sim.pty()));
  CHECK(bot.connect().ok());
  int ok = 0;
  double max_rtt = 0;
  for (int k = 0; k < 100; k++) {
    double rtt = 0;
    if (bot.ping(&rtt)) {
      ok++;
      max_rtt = std::max(max_rtt, rtt);
    }
  }
  CHECK(ok == 100);
  CHECK(max_rtt > 0 && max_rtt < 50);
  LinkStats s = bot.stats();
  CHECK(s.frames_tx >= 100 && s.frames_bad == 0 && s.timeouts == 0 && s.last_rtt_ms > 0);
}

TEST_CASE("TC-HOST-012", "MCU error codes are returned correctly to the application")
{
  SimProcess sim("hexapod");
  RobotClient bot(opts(sim.pty()));
  CHECK(bot.connect().ok());
  CHECK(bot.feet({{0, 0.1f, 0.0f, -0.08f}}).code == ErrorCode::State);  // not enabled
  CHECK(bot.enable(true).ok());
  CHECK(bot.set_joint_targets({{99, Mode::Position, 0.0f}}).code == ErrorCode::Param);
  CHECK(bot.set_joint_targets({{0, Mode::Velocity, 1.0f}}).code == ErrorCode::Unsupported);
  CHECK(bot.profile_command(77, {}).code == ErrorCode::Unsupported);
  CHECK(bot.feet({{0, 0.5f, 0.0f, 0.0f}}).code == ErrorCode::Range);
  CHECK(bot.set_telemetry(1000).code == ErrorCode::Range);
  CHECK(bot.set_joint_targets({}).code == ErrorCode::InvalidArgument);
  CHECK(bot.stats().timeouts == 0);
}

TEST_CASE("TC-HOST-013", "Foot control and reading back joint positions via telemetry")
{
  SimProcess sim("hexapod");
  ClientOptions o = opts(sim.pty());
  o.telemetry_hz = 50;
  RobotClient bot(o);
  std::atomic<int> n_cb{0};
  bot.on_joint_states([&](const JointStates &) { n_cb++; });
  CHECK(bot.connect().ok());
  CHECK(bot.enable(true).ok());
  CHECK(bot.feet({{0, 0.10f, 0.02f, -0.08f}}).ok());
  float c, f, t;
  leg_ik(0.10f, 0.02f, -0.08f, c, f, t);
  JointStates js;
  bool reached = wait_until([&] {
    return bot.joint_states(js) && std::fabs(js.position[0] - c) < 1e-3f &&
           std::fabs(js.position[1] - f) < 1e-3f && std::fabs(js.position[2] - t) < 1e-3f;
  }, 2000ms);
  CHECK(reached);
  n_cb = 0;
  std::this_thread::sleep_for(1000ms);
  CHECK(n_cb >= 45 && n_cb <= 55);  // telemetry 50 Hz
  CHECK(bot.telemetry_age_ms() >= 0 && bot.telemetry_age_ms() < 100);
}

TEST_CASE("TC-HOST-014", "Fire-and-forget (post) at 50 Hz; asynchronous ACK errors are counted")
{
  SimProcess sim("hexapod");
  ClientOptions o = opts(sim.pty());
  o.telemetry_hz = 50;
  RobotClient bot(o);
  CHECK(bot.connect().ok());
  CHECK(bot.enable(true).ok());
  int sent = 0;
  for (int k = 0; k < 50; k++) {  // 1 s, increasing target
    sent += bot.post_joint_targets({{0, Mode::Position, 0.01f * k}});
    std::this_thread::sleep_for(20ms);
  }
  CHECK(sent == 50);
  std::this_thread::sleep_for(200ms);
  CHECK(bot.stats().async_errors == 0);
  JointStates js;
  CHECK(bot.joint_states(js) && std::fabs(js.position[0] - 0.49f) < 0.02f);
  CHECK(bot.post_joint_targets({{99, Mode::Position, 0.0f}}));
  CHECK(wait_until([&] { return bot.stats().async_errors == 1; }, 500ms));
  CHECK(bot.last_async_error() == ErrorCode::Param);
  CHECK(bot.post_feet({{0, 0.9f, 0.0f, 0.0f}}));  // out of reach
  CHECK(wait_until([&] { return bot.stats().async_errors == 2; }, 500ms));
  CHECK(bot.last_async_error() == ErrorCode::Range);
  CHECK(bot.post_profile_command(77, {}));
  CHECK(wait_until([&] { return bot.stats().async_errors == 3; }, 500ms));
  CHECK(bot.last_async_error() == ErrorCode::Unsupported);
}

TEST_CASE("TC-HOST-015", "E-stop: status callback, ENABLE blocked, recovery via CLEAR_FAULT")
{
  SimProcess sim("hexapod");
  ClientOptions o = opts(sim.pty());
  o.telemetry_hz = 50;
  RobotClient bot(o);
  std::atomic<int> fault_seen{0};
  bot.on_status([&](const Status & s) {
    if (s.state == RobotState::Fault && (s.faults & FAULT_ESTOP_SW)) {
      fault_seen++;
    }
  });
  CHECK(bot.connect().ok());
  CHECK(bot.enable(true).ok());
  auto t0 = Clock::now();
  CHECK(bot.estop().ok());
  CHECK(wait_until([&] { return fault_seen > 0; }, 200ms));
  CHECK(Clock::now() - t0 < 200ms);
  CHECK(bot.enable(true).code == ErrorCode::State);
  CHECK(bot.clear_fault().ok());
  CHECK(bot.enable(true).ok());
  CHECK(wait_until([&] { return bot.status().state == RobotState::Enabled; }, 300ms));
}

TEST_CASE("TC-HOST-016", "Reading sensors from telemetry")
{
  SimProcess sim("hexapod");
  ClientOptions o = opts(sim.pty());
  o.telemetry_hz = 50;
  RobotClient bot(o);
  CHECK(bot.connect().ok());
  CHECK(wait_until([&] { return bot.sensors().size() == 2; }, 500ms));
  auto s = bot.sensors();
  CHECK(s.count(0) && s[0].values.size() == 1 && std::fabs(s[0].values[0] - 0.55f * 13.2f) < 0.01f);
  CHECK(s.count(1) && s[1].values.size() == 6);
}

TEST_CASE("TC-HOST-017", "Changing the telemetry rate while running")
{
  SimProcess sim("hexapod");
  RobotClient bot(opts(sim.pty()));
  std::atomic<int> n{0};
  bot.on_joint_states([&](const JointStates &) { n++; });
  CHECK(bot.connect().ok());
  CHECK(bot.set_telemetry(25).ok());
  std::this_thread::sleep_for(100ms);
  n = 0;
  std::this_thread::sleep_for(1000ms);
  std::printf("    25 Hz -> received %d JOINT_STATE/s\n", n.load());
  CHECK(n >= 21 && n <= 29);
  CHECK(bot.set_telemetry(0).ok());
  std::this_thread::sleep_for(100ms);
  n = 0;
  std::this_thread::sleep_for(500ms);
  CHECK(n == 0);
}

TEST_CASE("TC-HOST-018", "Joint calibration: applied on connect and after an MCU restart, refused while ENABLED")
{
  const std::string link = "/tmp/rc_host_test_cal_" + std::to_string(getpid());
  auto point_to = [&](const std::string & target) {
    std::string tmp = link + ".tmp";
    unlink(tmp.c_str());
    return symlink(target.c_str(), tmp.c_str()) == 0 && rename(tmp.c_str(), link.c_str()) == 0;
  };
  auto sim = std::make_unique<SimProcess>("hexapod");
  CHECK(point_to(sim->pty()));
  ClientOptions o = opts(link);
  o.reconnect_interval_ms = 200;
  o.calibration = {"hexapod", {{"L1_coxa", -1, 0.1f}, {"R1_tibia", 1, 0.2f}}};
  RobotClient bot(o);
  std::atomic<int> ups{0};
  bot.on_connection([&](bool c) { ups += c ? 1 : 0; });
  CHECK(bot.connect().ok());

  // Applied during the handshake; unlisted joints keep the firmware values
  Calibration c;
  CHECK(bot.get_calibration(c).ok());
  CHECK(c.robot == "hexapod" && c.joints.size() == 18);
  if (c.joints.size() == 18) {
    CHECK(c.joints[0].joint == "L1_coxa" && c.joints[0].direction == -1 && c.joints[0].offset == 0.1f);
    CHECK(c.joints[11].joint == "R1_tibia" && c.joints[11].direction == 1 && c.joints[11].offset == 0.2f);
    CHECK(c.joints[2].direction == 1);
    CHECK_NEAR(c.joints[2].offset, 1.5707963, 1e-6);  // L1_tibia from hexapod_config.c
  }

  // ENABLED: identical values accepted (reconnect case), a real change refused
  CHECK(bot.enable(true).ok());
  CHECK(bot.set_calibration({"", {{"L1_coxa", -1, 0.1f}}}).ok());
  CHECK(bot.set_calibration({"", {{"L1_coxa", 1, 0.0f}}}).code == ErrorCode::State);
  CHECK(bot.set_calibration({"", {{"no_such_joint", 1, 0.0f}}}).code == ErrorCode::InvalidArgument);
  CHECK(bot.enable(false).ok());
  CHECK(bot.set_calibration({"", {{"L1_coxa", 1, 0.3f}}}).ok());

  // MCU restart (RAM calibration lost): the reconnect handshake re-applies the latest values
  sim.reset();
  sim = std::make_unique<SimProcess>("hexapod");
  CHECK(point_to(sim->pty()));
  CHECK(wait_until([&] { return ups == 2; }, 3000ms));
  Calibration after;
  CHECK(bot.get_calibration(after).ok());
  CHECK(after.joints.size() == 18 && after.joints[0].direction == 1 && after.joints[0].offset == 0.3f &&
        after.joints[11].offset == 0.2f);
  bot.disconnect();
  unlink(link.c_str());

  // A file written for another robot is refused at connect time
  SimProcess sim2("hexapod");
  ClientOptions wrong = opts(sim2.pty());
  wrong.calibration = {"diffbot", {{"wheel_left", -1, 0.0f}}};
  RobotClient bot2(wrong);
  CHECK(bot2.connect().code == ErrorCode::InvalidArgument);
}

TEST_CASE("TC-HOST-020", "Differential drive: twist/post_twist, wheels track velocity")
{
  SimProcess sim("diffdrive");
  RobotClient bot(opts(sim.pty()));
  CHECK(bot.connect().ok());
  CHECK(bot.info().profile == "diff_drive");
  CHECK(bot.enable(true).ok());
  CHECK(bot.twist(0.3f, 0.0f).ok());
  for (int k = 0; k < 30; k++) {
    CHECK(bot.post_twist(0.3f, 0.0f));
    std::this_thread::sleep_for(50ms);
  }
  JointStates js;
  const float target = 0.3f / 0.033f;
  CHECK(bot.joint_states(js) && std::fabs(js.velocity[0] - target) < 0.1f * target &&
        std::fabs(js.velocity[1] - target) < 0.1f * target);
  CHECK(bot.stats().async_errors == 0);
}

TEST_CASE("TC-HOST-021", "MCU watchdog when the host stops sending; effect of heartbeat")
{
  {
    SimProcess sim("diffdrive");
    RobotClient bot(opts(sim.pty()));
    CHECK(bot.connect().ok());
    CHECK(bot.enable(true).ok());
    CHECK(bot.twist(0.2f, 0.0f).ok());
    CHECK(wait_until([&] { return bot.status().valid && (bot.status().faults & FAULT_CMD_TIMEOUT); }, 800ms));
    CHECK(bot.status().state == RobotState::Enabled);
  }
  {
    SimProcess sim("diffdrive");
    ClientOptions o = opts(sim.pty());
    o.heartbeat_ms = 100;  // periodic PING keeps the watchdog alive
    RobotClient bot(o);
    CHECK(bot.connect().ok());
    CHECK(bot.enable(true).ok());
    CHECK(bot.twist(0.0f, 0.0f).ok());
    std::this_thread::sleep_for(1000ms);
    CHECK(bot.status().valid && !(bot.status().faults & FAULT_CMD_TIMEOUT));
  }
}

// ---------------------------------------------------------------------------
TEST_CASE("TC-HOST-030", "Non-existent device -> IO_ERROR immediately")
{
  RobotClient bot(opts("/dev/no_such_device_rc"));
  auto t0 = Clock::now();
  CHECK(bot.connect().code == ErrorCode::IoError);
  CHECK(Clock::now() - t0 < 100ms);
  CHECK(!bot.connected());
  CHECK(bot.ping().code == ErrorCode::NotConnected);
}

TEST_CASE("TC-HOST-031", "Silent device -> TIMEOUT after retries, no hang")
{
  FakePty fake;
  ClientOptions o = opts(fake.path());
  o.request_timeout_ms = 100;
  o.retries = 1;
  RobotClient bot(o);
  auto t0 = Clock::now();
  CHECK(bot.connect().code == ErrorCode::Timeout);
  auto dt = Clock::now() - t0;
  CHECK(dt >= 190ms && dt < 600ms);
  CHECK(!bot.connected());
}

TEST_CASE("TC-HOST-032", "Device continuously sending garbage -> TIMEOUT, bad frames counted, no hang")
{
  FakePty fake;
  std::atomic<bool> stop{false};
  std::thread noise([&] {
    uint8_t junk[64];
    unsigned seed = 7;
    while (!stop) {
      for (auto & b : junk) {
        seed = seed * 1103515245u + 12345u;
        b = static_cast<uint8_t>(seed >> 16);
      }
      (void)!write(fake.master(), junk, sizeof junk);
      std::this_thread::sleep_for(2ms);
    }
  });
  ClientOptions o = opts(fake.path());
  o.request_timeout_ms = 100;
  o.retries = 1;
  RobotClient bot(o);
  CHECK(bot.connect().code == ErrorCode::Timeout);
  stop = true;
  noise.join();
}

TEST_CASE("TC-HOST-033", "MCU with a different protocol version -> PROTOCOL_MISMATCH")
{
  FakePty fake;
  std::atomic<bool> stop{false};
  std::thread mcu([&] {  // fake MCU: replies PONG with proto = 2
    proto::FrameSplitter sp;
    uint8_t buf[256];
    while (!stop) {
      ssize_t n = read(fake.master(), buf, sizeof buf);
      if (n <= 0) {
        std::this_thread::sleep_for(2ms);
        continue;
      }
      sp.feed(buf, static_cast<size_t>(n), [&](const uint8_t * p, size_t len) {
        if (len >= 2 && p[0] == proto::PING) {
          uint8_t out[16];
          rc_writer_t w;
          rc_writer_init(&w, out, sizeof out);
          rc_w_u8(&w, proto::PONG);
          rc_w_u8(&w, p[1]);
          rc_w_u8(&w, 2);
          rc_w_u32(&w, 0);
          proto::Bytes f = proto::frame(proto::Bytes(out, out + w.len));
          (void)!write(fake.master(), f.data(), f.size());
        }
      });
    }
  });
  RobotClient bot(opts(fake.path()));
  CHECK(bot.connect().code == ErrorCode::ProtocolMismatch);
  stop = true;
  mcu.join();
}

TEST_CASE("TC-HOST-034", "Connection loss and automatic reconnection (MCU restart)")
{
  const std::string link = "/tmp/rc_host_test_dev_" + std::to_string(getpid());
  auto point_to = [&](const std::string & target) {
    std::string tmp = link + ".tmp";
    unlink(tmp.c_str());
    return symlink(target.c_str(), tmp.c_str()) == 0 && rename(tmp.c_str(), link.c_str()) == 0;
  };
  auto sim = std::make_unique<SimProcess>("hexapod");
  CHECK(point_to(sim->pty()));
  ClientOptions o = opts(link);
  o.reconnect_interval_ms = 200;
  RobotClient bot(o);
  std::atomic<int> ups{0}, downs{0};
  bot.on_connection([&](bool c) { c ? ups++ : downs++; });
  CHECK(bot.connect().ok());
  CHECK(ups == 1);

  sim.reset();  // MCU "loses power"
  CHECK(wait_until([&] { return downs == 1; }, 1000ms));
  CHECK(!bot.connected());
  CHECK(bot.ping().code == ErrorCode::NotConnected);
  CHECK(!bot.post_twist(0, 0));

  sim = std::make_unique<SimProcess>("hexapod");  // MCU restarts (new pty)
  CHECK(point_to(sim->pty()));
  CHECK(wait_until([&] { return ups == 2; }, 3000ms));
  CHECK(bot.connected() && bot.ping().ok());
  CHECK(bot.info().joints.size() == 18);
  CHECK(bot.stats().reconnects == 1);
  bot.disconnect();
  unlink(link.c_str());
}

TEST_CASE("TC-HOST-035", "disconnect() then connect() again on the same object")
{
  SimProcess sim("hexapod");
  RobotClient bot(opts(sim.pty()));
  CHECK(bot.connect().ok());
  bot.disconnect();
  CHECK(!bot.connected());
  CHECK(bot.enable(true).code == ErrorCode::NotConnected);
  CHECK(bot.connect().ok());
  CHECK(bot.ping().ok());
}

TEST_CASE("TC-HOST-036", "Multiple threads sending commands concurrently")
{
  SimProcess sim("hexapod");
  RobotClient bot(opts(sim.pty()));
  CHECK(bot.connect().ok());
  std::atomic<int> ok{0};
  std::vector<std::thread> th;
  for (int t = 0; t < 4; t++) {
    th.emplace_back([&, t] {
      for (int k = 0; k < 50; k++) {
        Result r = (t % 2) ? bot.ping() : bot.set_telemetry(10);
        ok += r.ok();
      }
    });
  }
  for (auto & x : th) {
    x.join();
  }
  CHECK(ok == 200);
  CHECK(bot.stats().timeouts == 0);
}

TEST_CASE("TC-HOST-040", "rc_ctl tool: info, ping, describe, exit codes")
{
  if (tc::ctl_path.empty()) {
    CHECK(!"missing --ctl");
    return;
  }
  SimProcess sim("hexapod");
  const std::string c = tc::ctl_path + " -d " + sim.pty() + " ";
  CHECK(run(c + "info") == 0);
  CHECK(run(c + "ping 20") == 0);
  const std::string x = "/tmp/rc_ctl_test.xacro", y = "/tmp/rc_ctl_test.yaml";
  CHECK(run(c + "describe --xacro " + x + " --yaml " + y) == 0);
  std::ifstream fx(x), fy(y);
  std::string sx((std::istreambuf_iterator<char>(fx)), {}), sy((std::istreambuf_iterator<char>(fy)), {});
  CHECK(sx.find("hexapod_ros2_control") != std::string::npos && sx.find("L3_tibia") != std::string::npos);
  CHECK(sy.find("position_trajectory_controller") != std::string::npos);
  // record: CSV with one row per telemetry frame (hexapod default telemetry is 10 Hz)
  const std::string csv = "/tmp/rc_ctl_test.csv";
  CHECK(run(c + "record " + csv + " 1") == 0);
  std::ifstream fc(csv);
  std::string header, row;
  std::getline(fc, header);
  CHECK(header.rfind("host_time_s,mcu_ms,state,faults,pos_L1_coxa", 0) == 0);
  CHECK(header.find("vel_R3_tibia") != std::string::npos && header.find("s1_5") != std::string::npos);
  int rows = 0;
  bool same_width = true;
  const auto commas = [](const std::string & s) { return std::count(s.begin(), s.end(), ','); };
  while (std::getline(fc, row)) {
    rows++;
    same_width = same_width && commas(row) == commas(header);
  }
  CHECK(rows >= 5 && same_width);
  CHECK(run(c + "record /no_such_dir/x.csv 1") == 1);
  // calib: save -> set one joint -> show -> load the saved file back
  const std::string cf = "/tmp/rc_ctl_test_calib.yaml";
  CHECK(run(c + "calib save " + cf) == 0);
  std::ifstream fcal(cf);
  std::string scal((std::istreambuf_iterator<char>(fcal)), {});
  CHECK(scal.find("robot: hexapod") != std::string::npos && scal.find("L1_tibia:") != std::string::npos);
  CHECK(run(c + "calib set L1_coxa -1 0.05") == 0);
  CHECK(run(c + "calib show") == 0);
  std::ifstream fshow("/tmp/rc_ctl_test.out");
  std::string sshow((std::istreambuf_iterator<char>(fshow)), {});
  CHECK(sshow.find("L1_coxa:  {direction: -1, offset: 0.05}") != std::string::npos);
  CHECK(run(c + "calib load " + cf) == 0);
  CHECK(run(c + "calib set no_such_joint 1 0") == 2);
  CHECK(run(c + "calib set L1_coxa 2 0") == 2);
  CHECK(run(c + "calib load /no_such_dir/x.yaml") == 2);
  CHECK(run(c + "joint no_such_joint 0.1") == 2);
  CHECK(run(c + "foot 0 0.1 0 -0.08") == 1);  // not enabled -> MCU rejects
  CHECK(run(tc::ctl_path + " -d /dev/no_such_device_rc info") == 3);
  CHECK(run(tc::ctl_path) == 2);
}

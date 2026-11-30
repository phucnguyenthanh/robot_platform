// rc_ctl: command-line tool on the Pi to inspect, control and benchmark a robot_core MCU.
#include <algorithm>
#include <cerrno>
#include <cmath>
#include <memory>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rc_host/rc_host.hpp"

using namespace rc_host;
using namespace std::chrono_literals;

namespace
{

volatile std::sig_atomic_t g_stop = 0;
void on_sigint(int) { g_stop = 1; }

int usage()
{
  std::fprintf(stderr,
    "rc_ctl %s - control a robot_core MCU\n\n"
    "Usage: rc_ctl [-d DEVICE] [-b BAUD] [-t TIMEOUT_MS] COMMAND [args]\n"
    "  -d  serial port (default /dev/robot_mcu)\n"
    "  -b  baud (default 921600)\n\n"
    "Commands:\n"
    "  info                         robot and joint information\n"
    "  ping [N]                     measure round-trip time N times (default 100)\n"
    "  enable | disable | estop | clear\n"
    "  telemetry HZ                 set the telemetry rate\n"
    "  joint JOINT VALUE [position|velocity|effort]   JOINT = index or name\n"
    "  twist V W [SECONDS]          differential drive; repeat at 10 Hz for SECONDS then stop\n"
    "  foot LEG X Y Z               legged robot (metres, leg frame)\n"
    "  watch [SECONDS]              print state continuously\n"
    "  bench SECONDS HZ             send hold-position commands at HZ, measure errors and telemetry latency\n"
    "  record FILE.csv [SECONDS]    log every telemetry frame (joints, state, sensors) to CSV until Ctrl+C\n"
    "  calib show                   print the joint calibration the MCU is using (YAML)\n"
    "  calib save FILE.yaml         write it to a file, to edit and load later\n"
    "  calib load FILE.yaml         apply a calibration file (robot must not be ENABLED)\n"
    "  calib set JOINT DIR OFFSET   change one joint (DIR = 1 or -1; robot must not be ENABLED)\n"
    "                               calibration lives in MCU RAM until reset; ROS nodes re-apply\n"
    "                               their calibration_file on every connect\n"
    "  describe [--xacro FILE] [--yaml FILE] [--device PATH]\n"
    "                               generate ros2_control config from the MCU\n",
    VERSION);
  return 2;
}

int fail(const char * what, Result r)
{
  std::fprintf(stderr, "%s: %s\n", what, r.message());
  return 1;
}

void print_status(RobotClient & bot)
{
  Status st = bot.status();
  JointStates js;
  bool have = bot.joint_states(js);
  std::printf("\r%-9s faults=%-22s", st.valid ? to_string(st.state) : "?",
              st.valid ? (st.faults ? faults_to_string(st.faults).c_str() : "-") : "?");
  if (have) {
    size_t n = std::min<size_t>(js.position.size(), 6);
    for (size_t i = 0; i < n; i++) {
      std::printf(" %+6.3f", js.position[i]);
    }
    if (js.position.size() > n) {
      std::printf(" ...");
    }
  }
  for (const auto & [idx, s] : bot.sensors()) {
    std::printf(" | s%u:", idx);
    for (float v : s.values) {
      std::printf(" %.2f", v);
    }
  }
  std::printf("   ");
  std::fflush(stdout);
}

/// `record`: one CSV row per JOINT_STATE frame, with the latest STATUS and sensor values.
/// Columns: host_time_s (Unix time), mcu_ms, state, faults, pos_<joint>..., vel_<joint>..., s<i>_<k>...
int record(RobotClient & bot, const RobotInfo & info, const std::string & file, double secs)
{
  std::FILE * f = std::fopen(file.c_str(), "w");
  if (!f) {
    std::fprintf(stderr, "cannot write %s: %s\n", file.c_str(), std::strerror(errno));
    return 1;
  }
  // Callbacks run on the reader thread: only copy the frame into a queue, write from this thread.
  // Shared ownership: a callback copy may still be running on the reader thread after we return.
  struct Queue
  {
    std::mutex mtx;
    std::deque<JointStates> frames;
  };
  auto q = std::make_shared<Queue>();
  bot.on_joint_states([q](const JointStates & js) {
    std::lock_guard<std::mutex> lk(q->mtx);
    q->frames.push_back(js);
  });

  // Fix the sensor columns from the first telemetry cycle (each sensor reports a fixed value count).
  for (int k = 0; k < 100 && bot.sensors().size() < size_t{info.num_sensors} && !g_stop; k++) {
    std::this_thread::sleep_for(10ms);
  }
  std::vector<std::pair<uint8_t, size_t>> sensor_cols;
  for (const auto & [idx, s] : bot.sensors()) {
    sensor_cols.emplace_back(idx, s.values.size());
  }

  std::fprintf(f, "host_time_s,mcu_ms,state,faults");
  for (const char * kind : {"pos", "vel"}) {
    for (const auto & j : info.joints) {
      std::fprintf(f, ",%s_%s", kind, j.name.c_str());
    }
  }
  for (const auto & [idx, n] : sensor_cols) {
    for (size_t v = 0; v < n; v++) {
      std::fprintf(f, ",s%u_%zu", idx, v);
    }
  }
  std::fprintf(f, "\n");

  // steady_clock stamps -> wall-clock time, so logs can be lined up with other recordings.
  const double wall_offset =
    std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count() -
    std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
  long rows = 0;
  auto end = Clock::now() + std::chrono::duration<double>(secs);
  bool done = false;
  while (!done) {
    done = g_stop || Clock::now() >= end;
    if (!done) {
      std::this_thread::sleep_for(50ms);
    }
    std::deque<JointStates> batch;
    {
      std::lock_guard<std::mutex> lk(q->mtx);
      batch.swap(q->frames);
    }
    const Status st = bot.status();
    const auto sensors = bot.sensors();
    for (const JointStates & js : batch) {
      std::fprintf(f, "%.6f,%u,%s,%u", wall_offset + std::chrono::duration<double>(js.stamp.time_since_epoch()).count(),
                   js.mcu_ms, st.valid ? to_string(st.state) : "", st.valid ? st.faults : 0u);
      for (const auto * vec : {&js.position, &js.velocity}) {
        for (size_t j = 0; j < info.joints.size(); j++) {
          if (j < vec->size()) {
            std::fprintf(f, ",%.6g", (*vec)[j]);
          } else {
            std::fprintf(f, ",");
          }
        }
      }
      for (const auto & [idx, n] : sensor_cols) {
        auto it = sensors.find(idx);
        for (size_t v = 0; v < n; v++) {
          if (it != sensors.end() && v < it->second.values.size()) {
            std::fprintf(f, ",%.6g", it->second.values[v]);
          } else {
            std::fprintf(f, ",");
          }
        }
      }
      std::fprintf(f, "\n");
      rows++;
    }
    std::fflush(f);  // a crash or power loss keeps everything up to the last batch
  }
  bot.on_joint_states(nullptr);
  std::fclose(f);
  std::printf("wrote %ld rows to %s\n", rows, file.c_str());
  return rows > 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char ** argv)
{
  ClientOptions opt;
  int i = 1;
  for (; i < argc && argv[i][0] == '-'; i += 2) {
    if (i + 1 >= argc) {
      return usage();
    }
    if (!std::strcmp(argv[i], "-d")) {
      opt.device = argv[i + 1];
    } else if (!std::strcmp(argv[i], "-b")) {
      opt.baud = std::atoi(argv[i + 1]);
    } else if (!std::strcmp(argv[i], "-t")) {
      opt.request_timeout_ms = std::atoi(argv[i + 1]);
    } else {
      return usage();
    }
  }
  if (i >= argc) {
    return usage();
  }
  const std::string cmd = argv[i];
  std::vector<std::string> a(argv + i + 1, argv + argc);
  opt.auto_reconnect = (cmd == "watch");
  std::signal(SIGINT, on_sigint);

  RobotClient bot(opt);
  if (Result r = bot.connect(); !r) {
    std::fprintf(stderr, "Cannot connect to %s: %s\n", opt.device.c_str(), r.message());
    return 3;
  }
  const RobotInfo info = bot.info();

  if (cmd == "info") {
    std::printf("Robot   : %s\nProfile : %s\nProtocol: v%u\nControl : %u Hz\nSensors : %u\nJoints  : %zu\n",
                info.name.c_str(), info.profile.c_str(), info.protocol, info.control_hz,
                info.num_sensors, info.joints.size());
    for (const auto & j : info.joints) {
      std::printf("  [%2u] %-16s %-8s [%+.3f, %+.3f]  vmax %.2f\n", j.index, j.name.c_str(),
                  to_string(j.mode), j.min, j.max, j.max_vel);
    }
    return 0;
  }
  if (cmd == "ping") {
    int n = a.empty() ? 100 : std::atoi(a[0].c_str());
    std::vector<double> rtts;
    for (int k = 0; k < n && !g_stop; k++) {
      double rtt = 0;
      if (Result r = bot.ping(&rtt); !r) {
        return fail("ping", r);
      }
      rtts.push_back(rtt);
    }
    std::sort(rtts.begin(), rtts.end());
    double sum = 0;
    for (double v : rtts) {
      sum += v;
    }
    std::printf("%zu ping: min %.3f ms, avg %.3f ms, p99 %.3f ms, max %.3f ms\n", rtts.size(), rtts.front(),
                sum / rtts.size(), rtts[std::min(rtts.size() - 1, size_t(rtts.size() * 0.99))], rtts.back());
    return 0;
  }
  if (cmd == "enable" || cmd == "disable") {
    Result r = bot.enable(cmd == "enable");
    return r ? 0 : fail(cmd.c_str(), r);
  }
  if (cmd == "estop") {
    Result r = bot.estop();
    return r ? 0 : fail("estop", r);
  }
  if (cmd == "clear") {
    Result r = bot.clear_fault();
    return r ? 0 : fail("clear", r);
  }
  if (cmd == "telemetry" && a.size() == 1) {
    Result r = bot.set_telemetry(static_cast<uint16_t>(std::atoi(a[0].c_str())));
    return r ? 0 : fail("telemetry", r);
  }
  if (cmd == "joint" && a.size() >= 2) {
    int idx = info.index_of(a[0]);
    if (idx < 0) {
      char * end = nullptr;
      long v = std::strtol(a[0].c_str(), &end, 10);
      idx = (end && *end == '\0') ? static_cast<int>(v) : -1;
    }
    if (idx < 0 || idx > 255) {
      std::fprintf(stderr, "no joint '%s'\n", a[0].c_str());
      return 2;
    }
    Mode m = Mode::Position;
    if (a.size() > 2) {
      m = a[2] == "velocity" ? Mode::Velocity : a[2] == "effort" ? Mode::Effort : Mode::Position;
    }
    Result r = bot.set_joint_targets({{static_cast<uint8_t>(idx), m, std::stof(a[1])}});
    return r ? 0 : fail("joint", r);
  }
  if (cmd == "twist" && a.size() >= 2) {
    float v = std::stof(a[0]), w = std::stof(a[1]);
    double secs = a.size() > 2 ? std::stod(a[2]) : 0.0;
    Result r = bot.twist(v, w);
    if (!r) {
      return fail("twist", r);
    }
    auto end = Clock::now() + std::chrono::duration<double>(secs);
    while (secs > 0 && Clock::now() < end && !g_stop) {
      std::this_thread::sleep_for(100ms);
      bot.post_twist(v, w);
    }
    if (secs > 0) {
      bot.twist(0.0f, 0.0f);
    }
    return 0;
  }
  if (cmd == "foot" && a.size() == 4) {
    Result r = bot.feet({{static_cast<uint8_t>(std::atoi(a[0].c_str())), std::stof(a[1]), std::stof(a[2]),
                          std::stof(a[3])}});
    return r ? 0 : fail("foot", r);
  }
  if (cmd == "watch") {
    double secs = a.empty() ? 1e9 : std::stod(a[0]);
    auto end = Clock::now() + std::chrono::duration<double>(secs);
    while (Clock::now() < end && !g_stop) {
      print_status(bot);
      std::this_thread::sleep_for(100ms);
    }
    std::printf("\n");
    return 0;
  }
  if (cmd == "bench" && a.size() == 2) {
    double secs = std::stod(a[0]);
    int hz = std::max(1, std::atoi(a[1].c_str()));
    JointStates js;
    for (int k = 0; k < 50 && !bot.joint_states(js); k++) {
      std::this_thread::sleep_for(20ms);
    }
    if (js.position.empty()) {
      std::fprintf(stderr, "no telemetry received (is telemetry enabled on the MCU?)\n");
      return 1;
    }
    std::vector<JointTarget> hold;
    for (size_t j = 0; j < js.position.size(); j++) {
      if (info.joints.size() > j && info.joints[j].mode == Mode::Position) {
        hold.push_back({static_cast<uint8_t>(j), Mode::Position, js.position[j]});
      }
    }
    const auto period = std::chrono::nanoseconds(1000000000LL / hz);
    auto next = Clock::now();
    auto end = next + std::chrono::duration<double>(secs);
    double max_age = 0;
    long sent = 0, send_fail = 0;
    while (Clock::now() < end && !g_stop) {
      next += period;
      std::this_thread::sleep_until(next);
      if (!hold.empty()) {
        bot.post_joint_targets(hold) ? sent++ : send_fail++;
      } else {
        bot.ping() ? sent++ : send_fail++;
      }
      max_age = std::max(max_age, bot.telemetry_age_ms());
    }
    LinkStats s = bot.stats();
    std::printf("sent %ld (send errors %ld), ACK errors %llu, bad frames %llu, timeouts %llu, max telemetry age %.1f ms\n",
                sent, send_fail, (unsigned long long)s.async_errors, (unsigned long long)s.frames_bad,
                (unsigned long long)s.timeouts, max_age);
    return (send_fail || s.async_errors || s.frames_bad) ? 1 : 0;
  }
  if (cmd == "calib" && !a.empty()) {
    const std::string & sub = a[0];
    if ((sub == "show" && a.size() == 1) || (sub == "save" && a.size() == 2)) {
      Calibration c;
      if (Result r = bot.get_calibration(c); !r) {
        return fail("calib", r);
      }
      if (sub == "show") {
        std::printf("%s", format_calibration(c).c_str());
        return 0;
      }
      std::string err;
      if (!save_calibration(a[1], c, &err)) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 1;
      }
      std::printf("wrote %s (%zu joints)\n", a[1].c_str(), c.joints.size());
      return 0;
    }
    Calibration c;
    if (sub == "load" && a.size() == 2) {
      std::string err;
      if (!load_calibration(a[1], c, &err)) {
        std::fprintf(stderr, "%s\n", err.c_str());
        return 2;
      }
    } else if (sub == "set" && a.size() == 4) {
      char * end = nullptr;
      long dir = std::strtol(a[2].c_str(), &end, 10);
      if (!end || *end != '\0' || (dir != 1 && dir != -1)) {
        std::fprintf(stderr, "direction must be 1 or -1\n");
        return 2;
      }
      c.joints.push_back({a[1], static_cast<int>(dir), std::stof(a[3])});
    } else {
      return usage();
    }
    if (Result r = bot.set_calibration(c); !r) {
      return r.code == ErrorCode::InvalidArgument ? 2 : fail("calib", r);
    }
    std::printf("applied calibration to %zu joints\n", c.joints.size());
    return 0;
  }
  if (cmd == "record" && !a.empty()) {
    return record(bot, info, a[0], a.size() > 1 ? std::stod(a[1]) : 1e9);
  }
  if (cmd == "describe") {
    DescribeOptions d;
    d.device = opt.device;
    d.baud = opt.baud;
    std::string xacro_file, yaml_file;
    for (size_t k = 0; k + 1 < a.size(); k += 2) {
      if (a[k] == "--xacro") {
        xacro_file = a[k + 1];
      } else if (a[k] == "--yaml") {
        yaml_file = a[k + 1];
      } else if (a[k] == "--device") {
        d.device = a[k + 1];  // device path written into the config (default = the port in use)
      }
    }
    std::string x = make_ros2_control_xacro(info, d), y = make_controllers_yaml(info, d);
    if (xacro_file.empty() && yaml_file.empty()) {
      std::printf("%s\n---\n%s", x.c_str(), y.c_str());
      return 0;
    }
    if (!xacro_file.empty()) {
      std::ofstream(xacro_file) << x;
      std::printf("wrote %s\n", xacro_file.c_str());
    }
    if (!yaml_file.empty()) {
      std::ofstream(yaml_file) << y;
      std::printf("wrote %s\n", yaml_file.c_str());
    }
    return 0;
  }
  return usage();
}

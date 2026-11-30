#include "rc_host/calibration.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <optional>
#include <set>
#include <sstream>

namespace rc_host
{
namespace
{

std::string trim(const std::string & s)
{
  size_t b = s.find_first_not_of(" \t\r");
  if (b == std::string::npos) {
    return {};
  }
  size_t e = s.find_last_not_of(" \t\r");
  return s.substr(b, e - b + 1);
}

std::string unquote(const std::string & s)
{
  if (s.size() >= 2 && (s.front() == '"' || s.front() == '\'') && s.back() == s.front()) {
    return s.substr(1, s.size() - 2);
  }
  return s;
}

bool to_number(const std::string & s, double & v)
{
  if (s.empty()) {
    return false;
  }
  errno = 0;
  char * end = nullptr;
  v = std::strtod(s.c_str(), &end);
  return errno == 0 && end && *end == '\0' && std::isfinite(v);
}

/// Parser state for one joint being filled.
struct Pending
{
  JointCalibration jc;
  bool has_dir = false, has_off = false;
  int line = 0;
};

class Parser
{
public:
  Parser(Calibration & out, std::string * err, std::string source)
  : out_(out), err_(err), source_(std::move(source)) {}

  bool fail(int line, const std::string & msg)
  {
    if (err_) {
      *err_ = source_ + ":" + std::to_string(line) + ": " + msg;
    }
    return false;
  }

  bool set_field(Pending & p, const std::string & key, const std::string & value, int line)
  {
    double v = 0;
    if (!to_number(value, v)) {
      return fail(line, "'" + key + "' of joint '" + p.jc.joint + "' must be a number, got '" + value + "'");
    }
    if (key == "direction") {
      if (v != 1.0 && v != -1.0) {
        return fail(line, "direction of joint '" + p.jc.joint + "' must be 1 or -1");
      }
      p.jc.direction = static_cast<int>(v);
      p.has_dir = true;
    } else if (key == "offset") {
      p.jc.offset = static_cast<float>(v);
      p.has_off = true;
    } else {
      return fail(line, "unknown key '" + key + "' (expected direction, offset)");
    }
    return true;
  }

  bool finish_joint()
  {
    if (!cur_) {
      return true;
    }
    Pending p = *cur_;
    cur_.reset();
    if (!p.has_dir || !p.has_off) {
      return fail(p.line, "joint '" + p.jc.joint + "' needs both direction and offset");
    }
    if (!seen_.insert(p.jc.joint).second) {
      return fail(p.line, "joint '" + p.jc.joint + "' is listed twice");
    }
    out_.joints.push_back(p.jc);
    return true;
  }

  bool parse(const std::string & text)
  {
    out_ = Calibration{};
    std::istringstream in(text);
    std::string raw;
    int line = 0;
    bool in_joints = false;
    int joint_indent = -1;
    while (std::getline(in, raw)) {
      line++;
      std::string s = raw.substr(0, raw.find('#'));
      if (trim(s).empty()) {
        continue;
      }
      if (s.find('\t') != std::string::npos) {
        return fail(line, "tabs are not allowed, indent with spaces");
      }
      const int indent = static_cast<int>(s.find_first_not_of(' '));
      s = trim(s);
      const size_t colon = s.find(':');
      if (colon == std::string::npos) {
        return fail(line, "expected 'key: value'");
      }
      const std::string key = unquote(trim(s.substr(0, colon)));
      const std::string rest = trim(s.substr(colon + 1));

      if (indent == 0) {
        if (!finish_joint()) {
          return false;
        }
        in_joints = false;
        if (key == "robot") {
          out_.robot = unquote(rest);
        } else if (key == "joints") {
          if (!rest.empty() && rest != "{}") {
            return fail(line, "'joints:' must be followed by one joint per line");
          }
          in_joints = true;
          joint_indent = -1;
        } else {
          return fail(line, "unknown key '" + key + "' (expected robot, joints)");
        }
        continue;
      }
      if (!in_joints) {
        return fail(line, "unexpected indented line outside 'joints:'");
      }
      if (joint_indent < 0) {
        joint_indent = indent;
      }
      if (indent == joint_indent) {  // a new joint
        if (!finish_joint()) {
          return false;
        }
        if (key.empty()) {
          return fail(line, "empty joint name");
        }
        cur_ = Pending{};
        cur_->jc.joint = key;
        cur_->line = line;
        if (rest.empty()) {
          continue;  // block style: fields follow on deeper lines
        }
        if (rest.front() != '{' || rest.back() != '}') {
          return fail(line, "expected '{direction: D, offset: O}' or fields on the next lines");
        }
        std::stringstream fields(rest.substr(1, rest.size() - 2));
        std::string item;
        while (std::getline(fields, item, ',')) {
          if (trim(item).empty()) {
            continue;
          }
          const size_t c = item.find(':');
          if (c == std::string::npos) {
            return fail(line, "expected 'key: value' inside { }");
          }
          if (!set_field(*cur_, trim(item.substr(0, c)), trim(item.substr(c + 1)), line)) {
            return false;
          }
        }
      } else if (indent > joint_indent && cur_) {  // a field of the current block-style joint
        if (!set_field(*cur_, key, rest, line)) {
          return false;
        }
      } else {
        return fail(line, "inconsistent indentation");
      }
    }
    return finish_joint();
  }

private:
  Calibration & out_;
  std::string * err_;
  std::string source_;
  std::optional<Pending> cur_;
  std::set<std::string> seen_;
};

}  // namespace

bool parse_calibration(const std::string & text, Calibration & out, std::string * err, const std::string & source)
{
  Calibration tmp;
  if (!Parser(tmp, err, source).parse(text)) {
    return false;
  }
  out = std::move(tmp);
  return true;
}

bool load_calibration(const std::string & path, Calibration & out, std::string * err)
{
  std::ifstream f(path);
  if (!f) {
    if (err) {
      *err = "cannot read " + path + ": " + std::strerror(errno);
    }
    return false;
  }
  std::stringstream ss;
  ss << f.rdbuf();
  return parse_calibration(ss.str(), out, err, path);
}

std::string format_calibration(const Calibration & c)
{
  std::ostringstream o;
  o << "# robot_core joint calibration: actuator_value = direction * joint_value + offset\n"
       "# direction: 1 or -1. offset: actuator units (rad or m), used in POSITION mode.\n"
       "# Applied by rc_host on every connect; only accepted while the robot is not ENABLED.\n";
  if (!c.robot.empty()) {
    o << "robot: " << c.robot << "\n";
  }
  o << "joints:\n";
  size_t width = 0;
  for (const auto & j : c.joints) {
    width = std::max(width, j.joint.size());
  }
  for (const auto & j : c.joints) {
    // Shortest text that reads back as the same float: 0.05 stays "0.05", pi/2 keeps every digit.
    char off[32];
    for (int digits = 6; digits <= 9; digits++) {
      std::snprintf(off, sizeof off, "%.*g", digits, static_cast<double>(j.offset));
      if (std::strtof(off, nullptr) == j.offset) {
        break;
      }
    }
    o << "  " << j.joint << ":" << std::string(width - j.joint.size() + 1, ' ') << "{direction: "
      << (j.direction < 0 ? "-1" : " 1") << ", offset: " << off << "}\n";
  }
  return o.str();
}

bool save_calibration(const std::string & path, const Calibration & c, std::string * err)
{
  std::ofstream f(path);
  if (!f || !(f << format_calibration(c)) || !f.flush()) {
    if (err) {
      *err = "cannot write " + path + ": " + std::strerror(errno);
    }
    return false;
  }
  return true;
}

bool calibration_entries(const Calibration & c, const RobotInfo & info, std::vector<proto::CalibEntry> & out,
                         std::string * err)
{
  out.clear();
  if (!c.robot.empty() && c.robot != info.name) {
    if (err) {
      *err = "calibration is for robot '" + c.robot + "' but the MCU is '" + info.name + "'";
    }
    return false;
  }
  for (const auto & j : c.joints) {
    int idx = info.index_of(j.joint);
    if (idx < 0) {
      if (err) {
        *err = "calibration joint '" + j.joint + "' does not exist on MCU '" + info.name + "'";
      }
      return false;
    }
    out.push_back({static_cast<uint8_t>(idx), static_cast<int8_t>(j.direction < 0 ? -1 : 1), j.offset});
  }
  return true;
}

Calibration calibration_from_mcu(const RobotInfo & info, const proto::JointCalibMsg & msg)
{
  Calibration c;
  c.robot = info.name;
  for (size_t i = 0; i < msg.joints.size() && i < info.joints.size(); i++) {
    c.joints.push_back({info.joints[i].name, msg.joints[i].first < 0 ? -1 : 1, msg.joints[i].second});
  }
  return c;
}

}  // namespace rc_host

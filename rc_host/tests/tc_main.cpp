// Runs the test cases: rc_host_tests --sim PATH_RC_SIM [--ctl PATH_RC_CTL] [--json OUT] [--filter TC-HOST-01]
#include <algorithm>
#include <chrono>
#include <cstring>
#include <fstream>

#include "tc.hpp"

namespace tc
{
std::vector<Entry> & registry()
{
  static std::vector<Entry> r;
  return r;
}
std::string sim_path;
std::string ctl_path;

static int g_pass = 0, g_fail = 0;
static std::vector<std::string> g_msgs;

void pass() { g_pass++; }
void fail(const char * file, int line, const std::string & msg)
{
  g_fail++;
  const char * base = std::strrchr(file, '/');
  std::string m = std::string(base ? base + 1 : file) + ":" + std::to_string(line) + ": " + msg;
  std::printf("    FAIL %s\n", m.c_str());
  if (g_msgs.size() < 8) {
    g_msgs.push_back(m);
  }
}
}  // namespace tc

static std::string json_str(const std::string & s)
{
  std::string o = "\"";
  for (unsigned char c : s) {
    if (c == '"' || c == '\\') {
      o += '\\';
      o += static_cast<char>(c);
    } else if (c < 0x20) {
      char b[8];
      std::snprintf(b, sizeof b, "\\u%04x", c);
      o += b;
    } else {
      o += static_cast<char>(c);
    }
  }
  return o + "\"";
}

int main(int argc, char ** argv)
{
  std::string json, filter;
  for (int i = 1; i + 1 < argc; i += 2) {
    if (!std::strcmp(argv[i], "--sim")) {
      tc::sim_path = argv[i + 1];
    } else if (!std::strcmp(argv[i], "--ctl")) {
      tc::ctl_path = argv[i + 1];
    } else if (!std::strcmp(argv[i], "--json")) {
      json = argv[i + 1];
    } else if (!std::strcmp(argv[i], "--filter")) {
      filter = argv[i + 1];
    }
  }
  auto & reg = tc::registry();
  std::sort(reg.begin(), reg.end(), [](const tc::Entry & a, const tc::Entry & b) {
    return std::strcmp(a.id, b.id) < 0;
  });
  std::string out = "{\"suite\": \"rc_host\", \"results\": [\n";
  int n = 0, nfail = 0, checks = 0;
  for (const auto & e : reg) {
    if (!filter.empty() && std::string(e.id).rfind(filter, 0) != 0) {
      continue;
    }
    tc::g_pass = tc::g_fail = 0;
    tc::g_msgs.clear();
    auto t0 = std::chrono::steady_clock::now();
    e.fn();
    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    if (tc::g_pass + tc::g_fail == 0) {
      tc::fail(__FILE__, __LINE__, "test case has no checks");
    }
    const char * st = tc::g_fail ? "FAIL" : "PASS";
    std::printf("[%s] %-12s %s (%d checks, %.0f ms)\n", st, e.id, e.title, tc::g_pass + tc::g_fail, ms);
    std::fflush(stdout);
    if (n++) {
      out += ",\n";
    }
    char head[160];
    std::snprintf(head, sizeof head, ", \"status\": \"%s\", \"checks\": %d, \"failed\": %d, \"duration_ms\": %.1f, \"messages\": [",
                  st, tc::g_pass + tc::g_fail, tc::g_fail, ms);
    out += "  {\"id\": " + json_str(e.id) + ", \"title\": " + json_str(e.title) + head;
    for (size_t k = 0; k < tc::g_msgs.size(); k++) {
      out += (k ? "," : "") + json_str(tc::g_msgs[k]);
    }
    out += "]}";
    nfail += tc::g_fail != 0;
    checks += tc::g_pass + tc::g_fail;
  }
  out += "\n]}\n";
  if (!json.empty()) {
    std::ofstream(json) << out;
  }
  std::printf("\n%d test cases, %d passed, %d failed, %d checks\n", n, n - nfail, nfail, checks);
  return nfail ? 1 : 0;
}

#include "rc_host/realtime.hpp"

#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/utsname.h>

#include <cerrno>
#include <cstring>
#include <fstream>

namespace rc_host::rt
{
namespace
{
bool fail(std::string * err, const std::string & what, int code)
{
  if (err) {
    *err = what + ": " + std::strerror(code);
  }
  return false;
}
}  // namespace

bool set_thread_realtime(int priority, std::string * err)
{
  sched_param sp{};
  sp.sched_priority = priority;
  int r = pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp);
  return r == 0 ? true : fail(err, "SCHED_FIFO " + std::to_string(priority), r);
}

bool set_thread_affinity(int cpu, std::string * err)
{
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  int r = pthread_setaffinity_np(pthread_self(), sizeof set, &set);
  return r == 0 ? true : fail(err, "affinity CPU " + std::to_string(cpu), r);
}

bool lock_memory(std::string * err)
{
  return mlockall(MCL_CURRENT | MCL_FUTURE) == 0 ? true : fail(err, "mlockall", errno);
}

bool kernel_is_realtime()
{
  std::ifstream f("/sys/kernel/realtime");
  int v = 0;
  if (f >> v) {
    return v == 1;
  }
  utsname u{};
  return uname(&u) == 0 && std::strstr(u.version, "PREEMPT_RT") != nullptr;
}

}  // namespace rc_host::rt

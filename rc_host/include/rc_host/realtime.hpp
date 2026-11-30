// Real-time utilities for Linux (PREEMPT_RT or a regular kernel).
// Requires privileges: run as a user in a group with rtprio/memlock (see pi_setup/), or as root.
#pragma once

#include <string>

namespace rc_host::rt
{

/// Switch the current thread to SCHED_FIFO with priority 1..99.
bool set_thread_realtime(int priority, std::string * err = nullptr);
/// Pin the current thread to one CPU (Pi 4: 0..3).
bool set_thread_affinity(int cpu, std::string * err = nullptr);
/// Lock all process memory (avoids page faults in the control loop).
bool lock_memory(std::string * err = nullptr);
/// true if the running kernel is PREEMPT_RT.
bool kernel_is_realtime();

}  // namespace rc_host::rt

# rc_host

C++17 library running on the companion computer (Raspberry Pi) that talks to an MCU running the `robot_core` firmware. The library does not depend on ROS, so it can be used in a ROS 2 node, a ros2_control plugin, or a plain C++ program.

## Build

```bash
cmake -S rc_host -B build && cmake --build build -j4       # library + rc_ctl
cmake -S rc_host -B build -DRC_HOST_BUILD_TESTS=ON -DRC_HOST_SANITIZE=ON && cmake --build build -j4
./build/rc_host_tests --sim build/rc_sim --ctl build/rc_ctl  # 25 test cases
```

Framing (CRC/COBS) shares the file `robot_core/src/rc_protocol.c` with the firmware, so host and MCU cannot drift apart. The path to robot_core comes from `-DRC_CORE_DIR=...` (default `../robot_core`).

Using it from another CMake project (the ROS 2 packages do exactly this):

```cmake
find_package(rc_host REQUIRED)
target_link_libraries(my_target PRIVATE rc_host::rc_host)
```

## Usage

```cpp
#include <rc_host/rc_host.hpp>

rc_host::ClientOptions opt;
opt.device = "/dev/robot_mcu";
opt.telemetry_hz = 50;
rc_host::RobotClient bot(opt);

if (auto r = bot.connect(); !r) { std::cerr << r.message(); return 1; }
std::cout << bot.info().name << " has " << bot.info().joints.size() << " joints\n";

bot.enable(true);                                    // waits for ACK, returns Result
bot.feet({{0, 0.10f, 0.0f, -0.08f}});                // legged robot
bot.post_twist(0.2f, 0.0f);                          // fire-and-forget (control loop)

rc_host::JointStates js;
if (bot.joint_states(js)) { /* js.position, js.velocity */ }
bot.on_status([](const rc_host::Status & s) { /* called from the reader thread */ });
```

## Behaviour

| Topic | Behaviour |
|---|---|
| Handshake | Sends `0x00` to flush the MCU receiver, then PING (checks protocol version), GET_INFO, and SET_TELEMETRY if configured |
| Commands that wait for a reply | Wait for ACK/PONG by `seq`, up to `request_timeout_ms`. Commands that are safe to repeat (`ping, enable, set_telemetry, estop, clear_fault`) are resent up to `retries` times. Motion commands are **not** resent, because delivering a stale target late is more dangerous than reporting an error |
| Fire-and-forget `post_*` | Returns immediately. Errors in the ACK are counted in `stats().async_errors` and `last_async_error()` |
| Error codes | 0..−8: codes returned by the MCU (RC-SPEC-04 §5). From −100: host-side errors (`TIMEOUT, NOT_CONNECTED, IO_ERROR, PROTOCOL_MISMATCH, INVALID_ARGUMENT`) |
| Connection loss | Detected via HUP/EIO (cable unplugged, MCU reset). Calls `on_connection(false)`, commands return `NOT_CONNECTED`. Every `reconnect_interval_ms` it tries to reopen and handshake; on success it calls `on_connection(true)` |
| Threads | One reader thread (optionally with `rt_priority` SCHED_FIFO and `cpu`) and one supervisor thread. Every API is thread-safe. Callbacks run on the reader thread: keep them fast and do not call blocking commands inside them |
| Joint calibration | `opt.calibration` (load it with `load_calibration("file.yaml", opt.calibration, &err)`) is sent after GET_INFO in every handshake, including reconnects. If it does not match the MCU (robot name, joint names) or the MCU refuses it (ENABLED with different values), `connect()` fails. `set_calibration()` changes it at run time (and for later reconnects), `get_calibration()` reads what the MCU uses |
| Heartbeat | With `heartbeat_ms > 0` it PINGs automatically when idle. **Off by default**, because when enabled the MCU watchdog can no longer detect the application hanging |
| Port | termios raw 8N1, exclusive lock `TIOCEXCL`. Baud 9600..4000000 |

## rc_ctl

```
rc_ctl [-d DEVICE] [-b BAUD] [-t TIMEOUT_MS] COMMAND
  info | ping [N] | enable | disable | estop | clear | telemetry HZ
  joint JOINT VALUE [position|velocity|effort]
  twist V W [SECONDS] | foot LEG X Y Z | watch [SECONDS]
  bench SECONDS HZ       # send hold-position commands at HZ, measure errors and telemetry latency (for HIL tests)
  record FILE.csv [SECONDS]   # log every telemetry frame to CSV until Ctrl+C (time, state, faults, joints, sensors)
  calib show | save FILE.yaml | load FILE.yaml | set JOINT DIR OFFSET   # joint direction/offset (calibration.hpp)
  describe [--xacro F] [--yaml F] [--device D]   # generate ros2_control config from the MCU
```

Exit codes: 0 = OK, 1 = MCU rejected or command failed, 2 = bad syntax, 3 = could not connect.

## Test cases

| ID | Contents |
|---|---|
| TC-HOST-001..006 | Unit: frames byte-identical to the firmware, decoding every message type, FrameSplitter, config generation, input validation, calibration file parser/writer |
| TC-HOST-010..018 | Virtual hexapod: handshake, PING/RTT, MCU error codes, feet + telemetry, 50 Hz post + async errors, E-stop, sensors, telemetry rate change, calibration on connect / after an MCU restart / refused while ENABLED |
| TC-HOST-020..021 | Virtual differential drive: velocity tracking, watchdog and heartbeat |
| TC-HOST-030..036 | Robustness: no device, silent device, garbage-sending device, wrong version, disconnect/reconnect, disconnect/connect, multithreading |
| TC-HOST-040 | rc_ctl: commands and exit codes, `describe` output, `record` CSV layout, `calib save/set/show/load` |

TC-HOST-017 found a real firmware bug: telemetry dropped below its rate when the control tick had jitter. The bug was fixed in robot_core, together with test TC-TLM-004 and observation OBS-007.

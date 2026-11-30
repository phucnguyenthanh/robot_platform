# robot_platform

Personal project of **Phuc Nguyen** (<phuc.nguyenthanh130602@gmail.com>). Licensed under [Apache-2.0](LICENSE).

A shared platform for every robot: firmware on the microcontroller (**robot_core**) plus software on the Raspberry Pi 4 companion computer (**rc_host** + ROS 2 packages).

```
┌──────────────────────── Raspberry Pi 4 · Ubuntu 26.04 · ROS 2 Lyrical ───────────────────────┐
│                                                                                              │
│  Nav2 / MoveIt / your application                                                            │
│        │ cmd_vel, joint_commands, foot_targets            │ trajectory, cmd_vel (controller) │
│  ┌─────▼──────────────────────┐    OR    ┌────────────────▼─────────────────────────────┐    │
│  │ robot_core_bridge (node)   │          │ controller_manager + robot_core_hardware      │    │
│  │ "bridge" mode              │          │ "control" mode (ros2_control plugin)          │    │
│  └─────┬──────────────────────┘          └────────────────┬─────────────────────────────┘    │
│        └──────────────────┬───────────────────────────────┘                                  │
│                   ┌───────▼────────┐  C++17 library, no ROS dependency                       │
│                   │    rc_host     │  serial · handshake · ACK/timeout · telemetry cache ·   │
│                   │                │  auto-reconnect · realtime · ros2_control config gen    │
│                   └───────┬────────┘                                                         │
└───────────────────────────┼──────────────────────────────────────────────────────────────────┘
                            │ USB (ST-Link VCP → /dev/robot_mcu) or GPIO UART (/dev/ttyAMA0)
                            │ COBS + CRC16 frames (robot_core/docs/spec/RC-SPEC-04)
┌───────────────────────────▼──────────────────────────────────────────────────────────────────┐
│ STM32 Nucleo · robot_core (MCU firmware): control loop, safety, drivers, profiles            │
└──────────────────────────────────────────────────────────────────────────────────────────────┘
```

## Directories

| Directory | Contents |
|---|---|
| `robot_core/` | MCU firmware (C11) with its specs, tests and reports (see `robot_core/README.md` and `robot_core/docs/`) |
| `rc_host/` | C++17 library for the Pi + the `rc_ctl` tool + 25 test cases run against a virtual MCU ([README](rc_host/README.md)) |
| `ros2/robot_core_msgs` | Messages/services: `RobotStatus`, `FootTargets`, `SensorReading`, `ProfileCommand` |
| `ros2/robot_core_bridge` | ROS 2 node that does not need ros2_control |
| `ros2/robot_core_hardware` | ros2_control plugin `robot_core_hardware/RobotCoreSystem` |
| `ros2/robot_core_bringup` | Launch files, minimal URDF, sample hexapod/diffbot configs |
| `pi_setup/` | ROS 2 install, udev, UART, realtime, systemd for the Pi 4 ([README](pi_setup/README.md)) |
| `ci/` | `run_all.sh`: runs every automated check on a PC |

What is shared on the Pi and what is robot-specific:
- **Shared by every robot:** `rc_host` and the `ros2/*` packages. They do not know in advance how many joints the robot has; everything is queried from the MCU at connect time (`GET_INFO`).
- **Robot-specific:** the configuration on the MCU (`robot_core/examples/...`), plus, for control mode, 2 files in `config/` generated automatically by `rc_ctl describe`.

## Quick start on the Pi 4

```bash
# 1. Install (once) - details in pi_setup/README.md
git clone https://github.com/phucnguyenthanh/robot_platform.git ~/robot_platform
sudo ~/robot_platform/pi_setup/scripts/install_ros2.sh
sudo ~/robot_platform/pi_setup/scripts/setup_pi.sh --service
rosdep update && sudo reboot

# 2. Build
~/robot_platform/pi_setup/scripts/build_ws.sh          # -> ~/ros2_ws
source ~/ros2_ws/install/setup.bash

# 3. Plug in a Nucleo flashed with robot_core firmware, then check
~/robot_platform/pi_setup/scripts/check_system.sh
rc_ctl info
rc_ctl enable && rc_ctl foot 0 0.10 0.0 -0.08          # hexapod
rc_ctl watch
```

### Bridge mode (simplest)

```bash
ros2 launch robot_core_bringup bridge.launch.py
ros2 service call /robot_core_bridge/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /joint_states
ros2 topic echo /robot_core_bridge/status
# differential drive:
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}"
# legged robot:
ros2 topic pub --once /foot_targets robot_core_msgs/msg/FootTargets \
  "{feet: [{leg: 0, position: {x: 0.10, y: 0.0, z: -0.08}}]}"
```

### ros2_control mode (use standard controllers: JointTrajectoryController, DiffDriveController...)

```bash
# Generate the config from the connected MCU (once per robot)
cd ~/robot_platform/ros2/robot_core_bringup/config
rc_ctl describe --device /dev/robot_mcu --xacro myrobot_ros2_control.xacro --yaml myrobot_controllers.yaml
# read and fill in the TODO entries in the YAML (e.g. wheel_separation), then rebuild the workspace
ros2 launch robot_core_bringup control.launch.py robot:=myrobot
ros2 control list_controllers
```

The sample `hexapod_*` and `diffbot_*` configs in `config/` were generated with this same command from the virtual MCU.

### Joint calibration (direction and offset) in a YAML file

Each joint's `direction` (±1) and `offset` live in a YAML file on the Pi instead of being compiled into the firmware. The firmware values remain the defaults; rc_host sends the file to the MCU on every connect and reconnect (so an MCU reset is covered). The MCU refuses a change while the robot is ENABLED.

```bash
rc_ctl disable
rc_ctl calib save ~/hexapod_calibration.yaml        # start from what the MCU uses now
rc_ctl calib set L1_tibia 1 1.62                    # try a value (robot disabled), then:
rc_ctl enable && rc_ctl joint L1_tibia -1.9          # look at the servo, disable, repeat
nano ~/hexapod_calibration.yaml                     # or edit the file and: rc_ctl calib load FILE
```

```yaml
robot: hexapod                 # the file is refused for an MCU with another name
joints:
  L1_coxa:  {direction:  1, offset: 0}
  R1_tibia: {direction: -1, offset: -1.62}
```

Use it from ROS 2:

| Mode | How |
|---|---|
| bridge | `ros2 launch robot_core_bringup bridge.launch.py calibration_file:=$HOME/hexapod_calibration.yaml` |
| control | Put it next to the other generated files as `config/<robot>_calibration.yaml` (picked up automatically), or pass `calibration_file:=...` (`none` = firmware values) |

`config/*_calibration.example.yaml` show the firmware values of the sample robots; they are not loaded automatically. If the file cannot be read or does not match the MCU (unknown joint, other robot), the node does not start: running with a wrong calibration is worse than not running.

### Recording data

Record raw, time-stamped data first and analyse it later; never only a summary. Two paths:

| | With ROS 2 (either mode) | Without ROS (bench, HIL, `rc_ctl` only) |
|---|---|---|
| Command | `... launch ... record:=true` or `ros2 launch robot_core_bringup record.launch.py` | `rc_ctl record run1.csv [SECONDS]` |
| Format | rosbag2 **MCAP**, zstd-compressed, new file every 5 min | CSV, one row per telemetry frame |
| Contents | `/joint_states`, status/sensors/diagnostics, commands (`cmd_vel`, `foot_targets`, controller topics), TF | Wall-clock time, MCU time, state, faults, position/velocity per joint, every sensor value |
| Where | `~/robot_logs/<name>_<date>_<time>/` (`record_dir:=...`) | The given file |
| Open with | Foxglove Studio, PlotJuggler, `ros2 bag play`, Python `mcap`/`rosbags` | pandas, Excel, PlotJuggler |

```bash
ros2 launch robot_core_bringup bridge.launch.py record:=true record_dir:=/media/ssd/robot_logs
ros2 bag info ~/robot_logs/bridge_20261130_101500
rc_ctl record ~/bench/servo_test.csv 60
```

Notes:
- The topic filter is in `record.launch.py` (`TOPIC_REGEX`). Add high-bandwidth topics such as cameras deliberately; do not use `--all` on a Pi.
- Recordings are never deleted automatically. On an SD card, record to a USB SSD and clear old directories from time to time (`du -sh ~/robot_logs/*`).
- Write down what each recording was for (a `notes.txt` next to it is enough). An unlabelled log is rarely usable a month later.

## Two modes: which one?

| | bridge | control |
|---|---|---|
| Requires | `robot_core_bridge` | `controller_manager` + `robot_core_hardware` + URDF |
| High-level MCU commands (TWIST, FOOT_TARGETS) | Yes (`cmd_vel`, `foot_targets`) | No, controllers command each joint |
| Standard ROS controllers (Nav2 via diff_drive_controller, MoveIt via JTC) | No | Yes |
| Status/diagnostics | `~/status`, `/diagnostics` | GPIO state interface `robot_core_status/state, faults, connected` |
| Power on/off | `~/enable` service | Activating/deactivating the hardware component |

The two modes cannot run at the same time, because only one process may open the serial port (`rc_host` locks it with `TIOCEXCL`).

## Safety: when does the robot stop

| Fault | Detected by | Reaction |
|---|---|---|
| Application/ROS hangs, cable unplugged | MCU watchdog (`cmd_timeout_ms`) | MCU holds position (HOLD) or cuts power (DISABLE) |
| `cmd_vel` source goes silent | `robot_core_bridge` (`cmd_vel_timeout`) | Sends (0, 0) immediately, without waiting for the MCU watchdog |
| Connection lost, telemetry too old, MCU FAULT | `robot_core_hardware.read()` | Returns ERROR; ros2_control deactivates and sends DISABLE if still connected |
| Connection lost (bridge) | `rc_host` | Reconnects automatically; `~/status.connected = false`, diagnostics ERROR |
| E-stop button | MCU | FAULT within 1 cycle; requires `clear_fault` then `enable` |

rc_host's `heartbeat_ms` is **off** by default. If enabled, rc_host PINGs on its own, so the MCU watchdog can no longer detect your application hanging while rc_host keeps running.

## What has and has not been verified

Run `./ci/run_all.sh --tsan` on a PC:

| Part | How it is checked | Result |
|---|---|---|
| robot_core | 58 C test cases (ASan/UBSan) + 4 Python + 5 end-to-end; report in `robot_core/docs/test/RC-TR-test-report.md` | Pass |
| rc_host | 25 test cases against a virtual MCU built from the firmware itself (pty, real time): handshake, MCU errors, telemetry, E-stop, joint calibration, disconnect/reconnect, silent/garbage/wrong-version device, multithreading, rc_ctl. Run under ASan/UBSan **and** ThreadSanitizer | Pass |
| ROS 2 packages | Compiled against **stub** headers (Lyrical API): checks syntax, types, message field names, log formats; XML/YAML/launch are valid | Pass |
| Pi scripts | `bash -n`, file-editing commands tried on a copy | Pass |

What has **not** been run here:
- `colcon build` and real runs with ROS 2 Lyrical: the build machine has no ROS 2.
- A real Pi 4 and a real Nucleo.
- The embedded part of robot_core: 6 HIL tests remain.

The first time on the Pi, follow this order: `check_system.sh` → `rc_ctl info/ping` → bridge mode → control mode.

## Author and license

Copyright 2026 Phuc Nguyen <phuc.nguyenthanh130602@gmail.com>.

Licensed under the Apache License, Version 2.0: see [LICENSE](LICENSE) and [NOTICE](NOTICE). You may use, modify and redistribute this code, including commercially, as long as you keep the copyright and license notices and state your changes.

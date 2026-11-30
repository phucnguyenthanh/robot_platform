# RC-SPEC-08 — Robot configuration

| Document ID | RC-SPEC-08 | Version | 1.0 | Applies to | robot_core 1.1.0 |
|---|---|---|---|---|---|

## 1. Principle

A robot is described entirely by one `rc_robot_desc_t` variable and the arrays it points to (REQ-CFG-001). Two examples are provided, `examples/hexapod/hexapod_config.c` (18 servos, legged profile) and `examples/diffdrive/diffdrive_config.c` (2 DC motors with encoders, diff_drive profile); both share the entire core, drivers and profiles.

## 2. Fields

### 2.1 `rc_robot_desc_t`

| Field | Type | Meaning |
|---|---|---|
| `name` | `const char *` | Robot name, sent in INFO |
| `control_hz` | `u16` | Control loop frequency, > 0 |
| `telemetry_hz` | `u16` | Telemetry rate at startup, ≤ `control_hz`; 0 = off |
| `cmd_timeout_ms` | `u16` | Command watchdog; 0 = off |
| `timeout_policy` | enum | `RC_TIMEOUT_HOLD` or `RC_TIMEOUT_DISABLE` (RC-SPEC-07 §4) |
| `actuators, num_actuators` | array | List of actuators |
| `joints, num_joints` | array | List of joints, ≤ `RC_MAX_JOINTS` |
| `sensors, num_sensors` | array | List of sensors, ≤ `RC_MAX_SENSORS` |
| `profile, profile_cfg, profile_priv` | | Profile (may be NULL) with its own configuration and memory |
| `estop_pin, estop_active_low` | `i16`, `bool` | Logical GPIO of the emergency stop button (−1 if none) and its polarity |

### 2.2 `rc_joint_desc_t`

| Field | Meaning |
|---|---|
| `name` | Joint name (sent in JOINT_INFO) |
| `actuator` | Index into `actuators[]` |
| `mode` | Default mode at startup |
| `direction` | +1 or −1 (values < 0 are treated as −1, anything else as +1) |
| `offset` | Position offset, in the actuator frame |
| `min_pos, max_pos` | Position limits in the joint frame |
| `max_vel` | Velocity limit (> 0). In POSITION mode it limits how fast the setpoint moves |
| `home` | Position on ENABLE (open-loop servos) and the initial target value |

### 2.3 Run-time joint calibration (REQ-CFG-006)

`direction` and `offset` in the descriptor are **defaults**. The host can replace them per joint without reflashing:

| Item | Behaviour |
|---|---|
| Storage | `rc_joint_rt_t.direction/offset` in RAM. `rc_core_init` (every reset) copies them from the descriptor |
| Write | SET_JOINT_CALIB (RC-SPEC-04 §4.1): only the listed joints change; atomic; `direction` must be ±1, `offset` finite |
| When | Refused with STATE while ENABLED if any value changes; identical values are accepted in every state |
| Read | GET_JOINT_CALIB → JOINT_CALIB with every joint |
| Host side | rc_host keeps the values in a YAML file (`rc_ctl calib save/load`, `calibration_file` parameter of the ROS 2 nodes) and re-sends them on every connect, so an MCU reset never leaves the robot on stale defaults while the host believes otherwise |

Limits (`min_pos`, `max_pos`, `max_vel`, `home`) are in the joint frame and are not affected by calibration.

## 3. Validation rules in `rc_core_init` (REQ-CFG-002, REQ-CFG-003)

Checked in order; the first failure returns immediately.

| # | Rule | Error code |
|---|---|---|
| V1 | `r`, `desc` are non-NULL | PARAM |
| V2 | A HAL is registered | HW |
| V3 | `control_hz > 0`, `telemetry_hz ≤ control_hz`, `num_joints ≤ RC_MAX_JOINTS`, `num_sensors ≤ RC_MAX_SENSORS` | PARAM |
| V4 | When a count is > 0, the corresponding array pointer is non-NULL | PARAM |
| V5 | Each actuator: `ops` non-NULL, has `init/enable/write`, `modes ≠ 0` | PARAM |
| V6 | Each sensor: `ops` non-NULL, has `read` | PARAM |
| V7 | Each joint: `actuator < num_actuators`, valid `mode`, `min_pos ≤ max_pos`, `max_vel > 0`, `home ∈ [min_pos, max_pos]` | PARAM |
| V8 | The joint's default mode is supported by its actuator | UNSUPPORTED |
| V9 | No two joints share an actuator | PARAM |
| V10 | `init` of every actuator succeeds (followed by `enable(false)`) | HW |
| V11 | `init` of every sensor (if present) succeeds | HW |
| V12 | `init` of the profile (if present) succeeds | code returned by the profile (usually PARAM) |

Profile-specific rules (REQ-CFG-004): see RC-SPEC-06 §3.

## 4. Compile-time limits (`rc_config.h`)

| Macro | Default | Effect |
|---|---|---|
| `RC_MAX_JOINTS` | 32 | RAM ≈ 24 bytes/joint + maximum frame size |
| `RC_MAX_SENSORS` | 8 | Number of sensors |
| `RC_MAX_SENSOR_VALUES` | 8 | Sensor read buffer (on the stack) |
| `RC_MAX_PAYLOAD` | `8 + RC_MAX_JOINTS·8` | Largest message size |
| `RC_COMM_CHUNK` | 64 | Stack read buffer of `poll_comm` |

Override with `-D`, e.g. `-DRC_MAX_JOINTS=18` for a hexapod to save RAM. The host does not need to know these values because message sizes are derived from their contents.

## 5. Parameter selection guide

| Parameter | Suggestion |
|---|---|
| `control_hz` | RC servos: 50 (servos only accept 50 Hz pulses). DC with encoder: 100–1000 |
| `telemetry_hz` | 10–50. Check the bandwidth: JOINT_STATE ≈ 7 + 8n bytes |
| `cmd_timeout_ms` | 3–5 times the host's command period |
| `max_vel` (position joints) | Lower than the servo's real speed, so the setpoint does not run ahead of the servo |
| `direction/offset` | Calibration, no reflash needed: `rc_ctl calib set JOINT DIR OFFSET` (robot disabled), enable, send angle 0, observe, repeat; if left/right legs turn opposite ways for the same command, flip `direction`. Finally `rc_ctl calib save robot_calibration.yaml` |

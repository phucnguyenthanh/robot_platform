# RC-SPEC-02 — Requirements

| Document ID | RC-SPEC-02 | Version | 1.2 | Applies to | robot_core 1.1.0 |
|---|---|---|---|---|---|

This is the **single source** that defines requirements. The tables below are read by `tools/run_tests.py` to build the traceability matrix in the RC-TR report, so the format must be preserved: one requirement per row, with the ID in the first column.

**Verification methods:**

| Code | Method |
|---|---|
| T | Automated test on a PC |
| H | Test on hardware (HIL) |
| I | Code / document inspection |
| A | Analysis |

**Priority:** *Mandatory* is a release condition. *Should* is a quality goal.

## 1. General (GEN)

| ID | Requirement | Priority | Verification | Details |
|---|---|---|---|---|
| REQ-GEN-001 | Source code MUST be C11 and compile without warnings with `-Wall -Wextra -Werror -Wshadow -Wdouble-promotion -Wstrict-prototypes -Wundef` on GCC and Clang. | Mandatory | T | SPEC-01 C-01 |
| REQ-GEN-002 | The core, drivers and profiles MUST NOT use dynamic allocation (`malloc`, `calloc`, `realloc`, `free`). | Mandatory | T, I | SPEC-03 §6 |
| REQ-GEN-003 | The core, drivers and profiles MUST NOT call RTOS or vendor library APIs directly; they only use `rc_osal.h` and `rc_hal.h`. | Mandatory | T, I | SPEC-03 §2 |
| REQ-GEN-004 | Public headers MUST be usable from C++ (wrapped in `extern "C"`). | Should | T | SPEC-05 §1 |
| REQ-GEN-005 | All tests MUST run clean under AddressSanitizer and UndefinedBehaviorSanitizer. | Mandatory | T | RC-TP §4 |
| REQ-GEN-006 | The compile-time limits (`RC_MAX_JOINTS`, `RC_MAX_SENSORS`, `RC_MAX_SENSOR_VALUES`, `RC_MAX_PAYLOAD`, `RC_COMM_CHUNK`) MUST be overridable with `-D` macros. | Should | I | SPEC-08 §4 |

## 2. Ports (PRT)

| ID | Requirement | Priority | Verification | Details |
|---|---|---|---|---|
| REQ-PRT-001 | The OSAL MUST consist of exactly 5 functions: `rc_osal_time_us`, `rc_osal_sleep_ms`, `rc_osal_sleep_until`, `rc_osal_lock`, `rc_osal_unlock`. There must be ports for POSIX, FreeRTOS and Cortex-M bare-metal. | Mandatory | T | SPEC-05 §3 |
| REQ-PRT-002 | The HAL MUST be a table of function pointers. Functions the board lacks are left NULL, and a driver needing such a function MUST return `RC_ERR_HW` at init. | Mandatory | T | SPEC-05 §4 |
| REQ-PRT-003 | The STM32 port MUST support: timer PWM, PCA9685 over I2C, GPIO, 16/32-bit timer encoders, ADC, interrupt-driven UART reception and transmission via a DMA/IT ring buffer. | Mandatory | T, H | SPEC-05 §6 |
| REQ-PRT-004 | There MUST be a virtual MCU running on a PC, communicating over a fake serial port (pty), for testing host software without hardware. | Should | T | SPEC-05 §7 |

## 3. Configuration (CFG)

| ID | Requirement | Priority | Verification | Details |
|---|---|---|---|---|
| REQ-CFG-001 | A robot MUST be described entirely by `rc_robot_desc_t` data. Adding a new robot MUST NOT require changing the core. | Mandatory | T, I | SPEC-08 §1 |
| REQ-CFG-002 | `rc_core_init` MUST reject invalid configurations according to the rule table in SPEC-08 §3 and return the corresponding error code. | Mandatory | T | SPEC-08 §3 |
| REQ-CFG-003 | `rc_core_init` MUST return `RC_ERR_HW` when no HAL is registered or when a driver/sensor init reports a hardware error. | Mandatory | T | SPEC-08 §3 |
| REQ-CFG-004 | A profile MUST validate its own configuration in `init` and return `RC_ERR_PARAM` if it is invalid. | Mandatory | T | SPEC-06 §3 |
| REQ-CFG-005 | After `rc_core_init`, the robot MUST be in the DISABLED state, output no power, and position joint targets MUST equal `home`. | Mandatory | T | SPEC-07 §2 |
| REQ-CFG-006 | The host MUST be able to replace each joint's `direction` and `offset` at run time (SET_JOINT_CALIB) and read them back (GET_JOINT_CALIB). A change MUST be refused with `RC_ERR_STATE` while ENABLED (re-sending identical values is accepted), the command MUST be atomic, and the descriptor values MUST remain the defaults after a reset. | Mandatory | T | SPEC-08 §2.3 |

## 4. State machine (STM)

| ID | Requirement | Priority | Verification | Details |
|---|---|---|---|---|
| REQ-STM-001 | The robot MUST have exactly three states DISABLED, ENABLED, FAULT, with transitions according to the table in SPEC-07 §2. | Mandatory | T | SPEC-07 §2 |
| REQ-STM-002 | JOINT_TARGETS and PROFILE_CMD are only accepted in ENABLED. In other states they MUST return `RC_ERR_STATE`. | Mandatory | T | SPEC-07 §2 |
| REQ-STM-003 | FAULT can only be left via CLEAR_FAULT, returning to DISABLED. ENABLE MUST be rejected while in FAULT. | Mandatory | T | SPEC-07 §2 |
| REQ-STM-004 | On ENABLE: position joints of open-loop actuators start from `home`; position joints of feedback actuators start from the measured position; velocity/effort joints start from 0. | Mandatory | T | SPEC-07 §3 |
| REQ-STM-005 | DISABLE MUST cut power to every actuator immediately. | Mandatory | T | SPEC-07 §2 |

## 5. Control loop (CTL)

| ID | Requirement | Priority | Verification | Details |
|---|---|---|---|---|
| REQ-CTL-001 | The control loop MUST run with a fixed period `control_hz`. `rc_core_spin_once` (bare-metal) MUST keep the rate and MUST NOT run catch-up bursts after a delay. | Mandatory | T, H | SPEC-03 §4 |
| REQ-CTL-002 | Position targets MUST be clamped to `[min_pos, max_pos]`. The setpoint moves towards the target no faster than `max_vel · dt` per cycle and stops exactly at the target. | Mandatory | T | SPEC-03 §4.2 |
| REQ-CTL-003 | Velocity targets MUST be clamped to `±max_vel`; effort targets to `±1`. | Mandatory | T | SPEC-03 §4.2 |
| REQ-CTL-004 | Value sent to the actuator = `direction · joint + offset` (position) or `direction · joint` (velocity/effort). State read back is transformed in reverse. | Mandatory | T | SPEC-03 §4.3 |
| REQ-CTL-005 | Invalid targets (joint index, mode out of range, NaN/Inf) MUST be rejected with `RC_ERR_PARAM`. A mode the driver does not support MUST return `RC_ERR_UNSUPPORTED`. | Mandatory | T | SPEC-04 §5 |
| REQ-CTL-006 | When a joint's mode changes, the setpoint MUST be initialised from the current state (measured position, or velocity 0) to avoid a jump. | Mandatory | T | SPEC-03 §4.2 |
| REQ-CTL-007 | For open-loop actuators (`read == NULL`), the joint state MUST be estimated from the setpoint. | Mandatory | T | SPEC-03 §4.3 |
| REQ-CTL-008 | The driver's `update()` MUST be called every cycle, even while the robot is disabled, so the measured position stays fresh. | Mandatory | T | SPEC-05 §5 |

## 6. Safety (SAF)

| ID | Requirement | Priority | Verification | Details |
|---|---|---|---|---|
| REQ-SAF-001 | When `cmd_timeout_ms > 0`, the command watchdog MUST trigger when the host is silent longer than this value. The watchdog is refreshed by successful PING, JOINT_TARGETS and PROFILE_CMD. | Mandatory | T | SPEC-07 §4 |
| REQ-SAF-002 | With the HOLD policy: position joints keep their current setpoint, velocity/effort joints go to 0, the CMD_TIMEOUT flag is set, the robot stays ENABLED. The flag clears itself on a new valid command. | Mandatory | T | SPEC-07 §4 |
| REQ-SAF-003 | With the DISABLE policy: enter FAULT with the CMD_TIMEOUT flag and cut power. A new command MUST NOT recover automatically. | Mandatory | T | SPEC-07 §4 |
| REQ-SAF-004 | The ESTOP command MUST cut power, enter FAULT with the ESTOP_SW flag, and send STATUS immediately (without waiting for the telemetry period). | Mandatory | T | SPEC-07 §5 |
| REQ-SAF-005 | The physical E-stop button MUST be detected within at most 1 control cycle. CLEAR_FAULT MUST be rejected while the button is pressed. Releasing the button MUST NOT recover automatically. | Mandatory | T, H | SPEC-07 §5 |
| REQ-SAF-006 | ENABLE MUST be rejected (and FAULT entered) while the E-stop button is pressed. | Mandatory | T | SPEC-07 §5 |
| REQ-SAF-007 | When a driver reports an error on write, the core MUST enter FAULT with the DRIVER flag and disable every actuator. | Mandatory | T | SPEC-07 §5 |
| REQ-SAF-008 | Commands affecting several joints/legs MUST be atomic: if one entry is invalid, no entry is applied. | Mandatory | T | SPEC-04 §5 |
| REQ-SAF-009 | Malformed commands MUST NOT change the robot's state. | Mandatory | T | SPEC-04 §5 |

## 7. Protocol (PRO)

| ID | Requirement | Priority | Verification | Details |
|---|---|---|---|---|
| REQ-PRO-001 | Frames MUST be `COBS(payload + CRC16) + 0x00`. COBS is correct for every length (including the 254 boundary), can decode in place, and rejects corrupt data. | Mandatory | T | SPEC-04 §2 |
| REQ-PRO-002 | The CRC MUST be CRC-16/CCITT-FALSE (init 0xFFFF, poly 0x1021), stored little-endian. Frames with a bad CRC MUST be discarded. | Mandatory | T | SPEC-04 §2 |
| REQ-PRO-003 | Integers and floats MUST be little-endian (floats IEEE-754 binary32). The writer/reader MUST detect overflow. | Mandatory | T | SPEC-04 §3 |
| REQ-PRO-004 | Payloads have the form `[type:u8][seq:u8][body]`. Payloads shorter than 2 bytes MUST be ignored without a reply. | Mandatory | T | SPEC-04 §3 |
| REQ-PRO-005 | Every command except PING and GET_INFO MUST be answered with an ACK carrying the command's seq in the header and in `seq_echo`, plus an error code. | Mandatory | T | SPEC-04 §4 |
| REQ-PRO-006 | PING MUST be answered with PONG (protocol version, uptime). | Mandatory | T | SPEC-04 §4 |
| REQ-PRO-007 | GET_INFO MUST be answered with INFO and one JOINT_INFO per joint, with the command's seq. | Mandatory | T | SPEC-04 §4 |
| REQ-PRO-008 | Corrupt or oversized frames MUST be counted in `rx_frames_bad`. The receiver MUST resynchronise at the next 0x00 byte and must not overflow its buffer. | Mandatory | T | SPEC-04 §2.3 |
| REQ-PRO-009 | A body of the wrong length MUST be rejected with `RC_ERR_PARAM`. | Mandatory | T | SPEC-04 §5 |
| REQ-PRO-010 | An unsupported type or profile command MUST return `RC_ERR_UNSUPPORTED`. | Mandatory | T | SPEC-04 §5 |
| REQ-PRO-011 | `RC_MAX_PAYLOAD` MUST hold a JOINT_STATE for `RC_MAX_JOINTS` joints, and the largest encoded payload MUST fit in `RC_MAX_FRAME`. | Mandatory | T | SPEC-04 §2.2 |

## 8. Telemetry (TLM)

| ID | Requirement | Priority | Verification | Details |
|---|---|---|---|---|
| REQ-TLM-001 | Every telemetry period, the MCU MUST send JOINT_STATE, STATUS and SENSOR_DATA (one frame per sensor) at `telemetry_hz`, with an error ≤ 2% even when the control period has up to ±1.5 ms of jitter. | Mandatory | T | SPEC-04 §4 |
| REQ-TLM-002 | SET_TELEMETRY MUST be able to change the rate while running; 0 means off; a value greater than `control_hz` MUST return `RC_ERR_RANGE`. | Mandatory | T | SPEC-04 §4 |
| REQ-TLM-003 | Reported sensor values MUST match the configuration (ADC scale/offset, GPIO active-low). | Mandatory | T | SPEC-06 §2.4 |

## 9. Drivers (DRV)

| ID | Requirement | Priority | Verification | Details |
|---|---|---|---|---|
| REQ-DRV-001 | PWM servo: linear angle → pulse width mapping with clamping; POSITION only; 0 µs pulse when disabled; no pulses before the first `write` after enable. | Mandatory | T, H | SPEC-06 §2.1 |
| REQ-DRV-002 | DC motor with encoder: supports POSITION (P loop), VELOCITY (PI + feed-forward, integrator anti-windup) and EFFORT. On the simulation model, velocity tracking error ≤ 5% after 2 s. | Mandatory | T, H | SPEC-06 §2.2 |
| REQ-DRV-003 | The DC driver MUST handle encoder counter wrap-around past 32 bits correctly and support encoder reversal. | Mandatory | T | SPEC-06 §2.2 |
| REQ-DRV-004 | Open-loop DC motor: supports VELOCITY and EFFORT with `duty = v / max_vel`, no encoder required. | Mandatory | T | SPEC-06 §2.3 |
| REQ-DRV-005 | The DC driver MUST be able to drive H-bridges with 1 or 2 direction pins, clamp duty to [0, 1], and bring duty to 0 when disabled. | Mandatory | T | SPEC-06 §2.2 |
| REQ-DRV-006 | There MUST be an ADC sensor (`value = adc · scale + offset`) and a multi-pin GPIO sensor (with active-low support). | Mandatory | T | SPEC-06 §2.4 |

## 10. Profiles (PRF)

| ID | Requirement | Priority | Verification | Details |
|---|---|---|---|---|
| REQ-PRF-001 | The `joint_direct` profile has no high-level commands: PROFILE_CMD returns UNSUPPORTED, JOINT_TARGETS works normally. | Mandatory | T | SPEC-06 §3.1 |
| REQ-PRF-002 | `diff_drive`: TWIST(v, w) is converted to wheel velocities using the formula in SPEC-06 §3.2; v and w are clamped; on saturation all wheels are scaled by the same ratio; `on_stop` brings the wheels to 0. | Mandatory | T | SPEC-06 §3.2 |
| REQ-PRF-003 | `legged`: 3-DOF leg IK following the angle conventions in SPEC-06 §3.3, IK/FK round-trip error ≤ 0.1 mm; out-of-reach or NaN points MUST be rejected. | Mandatory | T | SPEC-06 §3.3 |
| REQ-PRF-004 | FOOT_TARGETS MUST check joint limits after solving IK and be atomic across every leg in the command. | Mandatory | T | SPEC-06 §3.3 |

## 11. Host tools (HST)

| ID | Requirement | Priority | Verification | Details |
|---|---|---|---|---|
| REQ-HST-001 | The Python library MUST produce frames byte-identical to the C firmware for the same payload. | Mandatory | T | SPEC-04 §6 |
| REQ-HST-002 | The Python library MUST decode every MCU → host message, and the frame splitter MUST resynchronise after corrupt data. | Mandatory | T | SPEC-04 §6 |
| REQ-HST-003 | `RobotLink` MUST work with a real serial port (pyserial) or with any port object that has `read/write/close`. | Should | T | SPEC-04 §6 |

## 12. Non-functional (NFR)

| ID | Requirement | Priority | Verification | Details |
|---|---|---|---|---|
| REQ-NFR-001 | The size of `rc_robot_t` MUST be ≤ 2048 bytes with `RC_MAX_JOINTS = 32`. | Mandatory | T | SPEC-03 §6 |
| REQ-NFR-002 | On FreeRTOS (1 kHz tick), the jitter of a 50 Hz control period SHOULD be ≤ 1 ms. | Should | H | SPEC-03 §4 |
| REQ-NFR-003 | At 921600 baud with 50 Hz telemetry, no UART frames SHOULD be lost over 10 minutes. | Should | H | SPEC-05 §6 |
| REQ-NFR-004 | After calibration, servo pulse width via the PCA9685 SHOULD be within ±10 µs. | Should | H | SPEC-06 §2.1 |

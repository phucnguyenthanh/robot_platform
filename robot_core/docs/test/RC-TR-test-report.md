# RC-TR — Test Result Report

> **Auto-generated document** by `tools/run_tests.py` (`make report`). Do not edit by hand; manual notes go in `RC-OBS-observations.md`.

| Item | Value |
|---|---|
| Document ID | RC-TR |
| Software | robot_core 1.1.0 |
| Run time | 2026-11-30 14:44:44 UTC (UTC+0000) |
| Commit | none (not a git repository) |
| Reference documents | RC-SPEC-02 (requirements), RC-TC (test cases), RC-TP (plan) |

## 1. Environment

| Component | Version |
|---|---|
| Operating system | Linux-6.18.58.1-microsoft-standard-WSL2-x86_64-with-glibc2.39 |
| GCC | gcc (Ubuntu 13.3.0-6ubuntu2~24.04.1) 13.3.0 |
| Clang | Ubuntu clang version 18.1.3 (1ubuntu1) |
| Python | 3.12.3 |
| Sanitizer | AddressSanitizer + UndefinedBehaviorSanitizer (test C) |
| Hardware | None (HIL: see §3, Hardware level) |

## 2. Summary

| Level | TCs | Pass | Fail | Not run | Checks |
|---|---|---|---|---|---|
| Build | 6 | 6 | 0 | 0 | 6 |
| Unit | 16 | 16 | 0 | 0 | 1299 |
| Integration | 42 | 42 | 0 | 0 | 601 |
| Host | 4 | 4 | 0 | 0 | 42 |
| System | 5 | 5 | 0 | 0 | 15 |
| Hardware | 6 | 0 | 0 | 6 | 0 |
| **Total** | **79** | **73** | **0** | **6** | **1963** |

**Conclusion:** **All automated tests pass.** Ready to proceed to hardware testing (RC-TP §6.2). Not yet ready for the 1.0 release: 6 HIL tests not yet passed/run.

## 3. Results by test case

### Build

| ID | Title | Result | Checks | Time (ms) |
|---|---|---|---|---|
| TC-BLD-001 | GCC build with -Werror (core, tests, virtual MCU) | PASS | 1/1 | 0.0 |
| TC-BLD-002 | Clang build with -Werror (core, drivers, profiles, POSIX port) | PASS | 1/1 | 0.0 |
| TC-BLD-003 | Embedded ports compile with stub headers (FreeRTOS, Cortex-M, STM32) | PASS | 1/1 | 0.0 |
| TC-BLD-004 | Public headers compile as C++17 | PASS | 1/1 | 0.0 |
| TC-BLD-005 | All C tests run under ASan/UBSan without errors | PASS | 1/1 | 0.0 |
| TC-BLD-006 | Code scan: no dynamic allocation, no RTOS/vendor API calls in the core | PASS | 1/1 | 0.0 |

### Unit

| ID | Title | Result | Checks | Time (ms) |
|---|---|---|---|---|
| TC-PRO-001 | CRC16-CCITT for the standard check value | PASS | 2/2 | 0.0 |
| TC-PRO-002 | COBS encode/decode round trip, 254-byte boundary, no zero bytes left | PASS | 81/81 | 0.2 |
| TC-PRO-003 | COBS in-place decode (in == out) | PASS | 17/17 | 0.2 |
| TC-PRO-004 | Encoding reports errors on short buffers / bad parameters | PASS | 4/4 | 0.0 |
| TC-PRO-005 | CRC frame: round trip and bit-flip detection at every position | PASS | 13/13 | 0.0 |
| TC-PRO-006 | Little-endian writer/reader and overflow detection | PASS | 9/9 | 0.0 |
| TC-PRO-007 | COBS rejects corrupt data | PASS | 5/5 | 0.0 |
| TC-NFR-001 | Memory budget and maximum frame size | PASS | 4/4 | 0.0 |
| TC-DRV-001 | Servo: linear angle -> pulse width mapping, clamped at limits | PASS | 16/16 | 0.0 |
| TC-DRV-002 | Servo: POSITION mode only, no pulses when disabled | PASS | 12/12 | 0.0 |
| TC-DRV-004 | DC: 32-bit encoder wrap-around and reversed encoder | PASS | 7/7 | 0.1 |
| TC-DRV-005 | Open-loop DC: duty = v/max_vel, no encoder needed | PASS | 9/9 | 0.0 |
| TC-DRV-006 | DC: IN1/IN2 direction pins, duty clamping, off goes to 0 | PASS | 10/10 | 0.0 |
| TC-DRV-007 | ADC (scale/offset) and GPIO sensors; missing HAL -> HW | PASS | 9/9 | 0.0 |
| TC-PRF-001 | IK/FK round trip on a point grid, error <= 0.1 mm | PASS | 1097/1097 | 0.9 |
| TC-PRF-007 | IK rejects NaN input, too close, too far | PASS | 4/4 | 0.0 |

### Integration

| ID | Title | Result | Checks | Time (ms) |
|---|---|---|---|---|
| TC-CFG-001 | Init with the sample config: DISABLED, no power output | PASS | 24/24 | 0.1 |
| TC-CFG-002 | Reject invalid configs (actuator, mode, limits, rates...) | PASS | 13/13 | 0.0 |
| TC-CFG-003 | Missing HAL or HAL missing a required function -> RC_ERR_HW | PASS | 3/3 | 0.0 |
| TC-CFG-004 | Profile validates its own configuration | PASS | 4/4 | 0.1 |
| TC-CFG-005 | SET/GET_JOINT_CALIB: applied when not ENABLED, atomic, validated, read back | PASS | 40/40 | 0.1 |
| TC-COM-001 | PING/PONG, PING refreshes the command watchdog | PASS | 17/17 | 0.4 |
| TC-COM-002 | GET_INFO returns INFO + JOINT_INFO with correct contents | PASS | 33/33 | 0.0 |
| TC-COM-003 | Unsupported command/profile command -> UNSUPPORTED | PASS | 21/21 | 0.1 |
| TC-COM-004 | Bad frames are counted, the receiver resynchronises | PASS | 10/10 | 0.0 |
| TC-COM-005 | Oversized frames are dropped, no buffer overflow | PASS | 4/4 | 0.0 |
| TC-COM-006 | Wrong body length -> PARAM, state unchanged | PASS | 14/14 | 0.0 |
| TC-COM-007 | Payload missing seq is ignored, no reply | PASS | 3/3 | 0.0 |
| TC-STM-001 | ENABLE: DISABLED -> ENABLED, servos go to home | PASS | 24/24 | 0.0 |
| TC-STM-002 | DISABLE cuts power (servo 0 µs, duty 0) | PASS | 17/17 | 0.5 |
| TC-STM-003 | Motion commands rejected while not ENABLED | PASS | 9/9 | 0.0 |
| TC-STM-004 | Cycle FAULT -> CLEAR_FAULT -> DISABLED -> ENABLED | PASS | 19/19 | 0.1 |
| TC-STM-005 | ENABLE with a feedback actuator starts from the measured position | PASS | 7/7 | 0.1 |
| TC-CTL-001 | Position joint rate limit (max_vel * dt) | PASS | 11/11 | 0.1 |
| TC-CTL-002 | Position target clamped to [min_pos, max_pos] | PASS | 10/10 | 0.2 |
| TC-CTL-003 | direction/offset transform in both directions | PASS | 9/9 | 0.0 |
| TC-CTL-004 | Reject bad targets; multi-joint commands are atomic | PASS | 19/19 | 0.0 |
| TC-CTL-005 | VELOCITY <-> POSITION mode switch without a jump | PASS | 12/12 | 0.1 |
| TC-CTL-006 | Velocity clamped to ±max_vel and effort to ±1 | PASS | 11/11 | 0.0 |
| TC-CTL-007 | spin_once keeps the rate, no catch-up burst after a delay | PASS | 4/4 | 0.2 |
| TC-CTL-008 | State estimation for open-loop actuators | PASS | 8/8 | 0.0 |
| TC-SAF-001 | Command loss (HOLD): hold position mid-move, auto-recover | PASS | 17/17 | 0.2 |
| TC-SAF-002 | Command loss (HOLD): velocity joints go to 0 | PASS | 29/29 | 0.4 |
| TC-SAF-003 | Command loss (DISABLE): enter FAULT, requires CLEAR_FAULT | PASS | 16/16 | 0.1 |
| TC-SAF-004 | Software E-stop: cut power, send STATUS immediately | PASS | 8/8 | 0.0 |
| TC-SAF-005 | Hardware E-stop: react within 1 cycle, block CLEAR while pressed | PASS | 14/14 | 0.0 |
| TC-SAF-006 | Cannot ENABLE while the E-stop button is pressed | PASS | 5/5 | 0.0 |
| TC-SAF-007 | Driver write error -> FAULT DRIVER, all actuators disabled | PASS | 5/5 | 0.0 |
| TC-TLM-001 | Telemetry at the right rate and format | PASS | 6/6 | 0.1 |
| TC-TLM-002 | SET_TELEMETRY: off, change rate, reject > control_hz | PASS | 9/9 | 0.4 |
| TC-TLM-003 | ADC sensor values (scale) and GPIO (active low) | PASS | 13/13 | 0.0 |
| TC-TLM-004 | Telemetry keeps its rate when the control period has jitter | PASS | 4/4 | 2.2 |
| TC-DRV-003 | DC + encoder: PI velocity tracking error <= 5% after 2 s | PASS | 46/46 | 0.5 |
| TC-PRF-002 | FOOT_TARGETS: joint targets = IK, foot reaches the right spot | PASS | 16/16 | 0.3 |
| TC-PRF-003 | Atomic FOOT_TARGETS: one bad leg -> no leg changes | PASS | 29/29 | 0.0 |
| TC-PRF-004 | Differential drive: straight-line and spin-in-place kinematics | PASS | 17/17 | 0.0 |
| TC-PRF-005 | Differential drive: saturation keeps the wheel ratio, clamps v/w | PASS | 13/13 | 0.0 |
| TC-PRF-006 | IK valid but beyond joint limits -> RANGE | PASS | 8/8 | 0.0 |

### Host

| ID | Title | Result | Checks | Time (ms) |
|---|---|---|---|---|
| TC-HST-001 | Python CRC16 and COBS match the spec | PASS | 28/28 | 2.8 |
| TC-HST-002 | Python frames byte-identical to C firmware frames | PASS | 5/5 | 8.2 |
| TC-HST-003 | Decoding MCU -> host messages | PASS | 7/7 | 12.3 |
| TC-HST-004 | FrameSplitter drops bad frames and resynchronises | PASS | 2/2 | 0.0 |

### System

| ID | Title | Result | Checks | Time (ms) |
|---|---|---|---|---|
| TC-SYS-001 | Hexapod over serial: robot identification (INFO, JOINT_INFO, PING) | PASS | 3/3 | 4.8 |
| TC-SYS-002 | Hexapod over serial: foot control, read back via telemetry | PASS | 3/3 | 810.9 |
| TC-SYS-003 | Hexapod over serial: sensors and E-stop | PASS | 4/4 | 157.1 |
| TC-SYS-004 | Differential drive over serial: wheel velocity tracking | PASS | 2/2 | 1537.7 |
| TC-SYS-005 | Differential drive over serial: stops by itself when the host stops sending | PASS | 3/3 | 667.0 |

### Hardware

| ID | Title | Result | Checks | Time (ms) |
|---|---|---|---|---|
| TC-HIL-001 | Nucleo: PING/GET_INFO over the ST-Link VCP | NOT RUN | — | — |
| TC-HIL-002 | PCA9685: measure 500/1500/2500 µs pulse widths | NOT RUN | — | — |
| TC-HIL-003 | FreeRTOS: 50 Hz control period jitter | NOT RUN | — | — |
| TC-HIL-004 | Physical E-stop button cuts power within 1 cycle | NOT RUN | — | — |
| TC-HIL-005 | Real motor: encoder direction and PI tuning | NOT RUN | — | — |
| TC-HIL-006 | UART under 50 Hz telemetry load for 10 minutes without lost frames | NOT RUN | — | — |

## 4. Failure details and notes from the run

_No failures._

## 5. Requirements traceability matrix

| Verdict | Requirements |
|---|---|
| PASS | 60 |
| PASS (PC), AWAITING HIL | 5 |
| NOT VERIFIED | 3 |
| MANUAL REVIEW | 1 |
| **Total** | **69** |

| Requirement | Priority | Verification | Test cases (result) | Verdict |
|---|---|---|---|---|
| REQ-GEN-001 | Mandatory | T | TC-BLD-001 (PASS), TC-BLD-002 (PASS) | **PASS** |
| REQ-GEN-002 | Mandatory | T, I | TC-BLD-006 (PASS) | **PASS** |
| REQ-GEN-003 | Mandatory | T, I | TC-BLD-006 (PASS) | **PASS** |
| REQ-GEN-004 | Should | T | TC-BLD-004 (PASS) | **PASS** |
| REQ-GEN-005 | Mandatory | T | TC-BLD-005 (PASS) | **PASS** |
| REQ-GEN-006 | Should | I | — | **MANUAL REVIEW** |
| REQ-PRT-001 | Mandatory | T | TC-BLD-003 (PASS) | **PASS** |
| REQ-PRT-002 | Mandatory | T | TC-CFG-003 (PASS), TC-DRV-007 (PASS) | **PASS** |
| REQ-PRT-003 | Mandatory | T, H | TC-BLD-003 (PASS), TC-HIL-001 (NOT RUN) | **PASS (PC), AWAITING HIL** |
| REQ-PRT-004 | Should | T | TC-SYS-001 (PASS), TC-SYS-002 (PASS) | **PASS** |
| REQ-CFG-001 | Mandatory | T, I | TC-CFG-001 (PASS) | **PASS** |
| REQ-CFG-002 | Mandatory | T | TC-CFG-002 (PASS) | **PASS** |
| REQ-CFG-003 | Mandatory | T | TC-CFG-003 (PASS) | **PASS** |
| REQ-CFG-004 | Mandatory | T | TC-CFG-004 (PASS) | **PASS** |
| REQ-CFG-005 | Mandatory | T | TC-CFG-001 (PASS) | **PASS** |
| REQ-CFG-006 | Mandatory | T | TC-CFG-005 (PASS) | **PASS** |
| REQ-STM-001 | Mandatory | T | TC-STM-001 (PASS), TC-STM-002 (PASS), TC-STM-004 (PASS) | **PASS** |
| REQ-STM-002 | Mandatory | T | TC-STM-003 (PASS), TC-SYS-002 (PASS) | **PASS** |
| REQ-STM-003 | Mandatory | T | TC-STM-004 (PASS), TC-SAF-003 (PASS), TC-SAF-005 (PASS) | **PASS** |
| REQ-STM-004 | Mandatory | T | TC-STM-001 (PASS), TC-STM-005 (PASS) | **PASS** |
| REQ-STM-005 | Mandatory | T | TC-STM-002 (PASS) | **PASS** |
| REQ-CTL-001 | Mandatory | T, H | TC-CTL-007 (PASS), TC-HIL-003 (NOT RUN) | **PASS (PC), AWAITING HIL** |
| REQ-CTL-002 | Mandatory | T | TC-CTL-001 (PASS), TC-CTL-002 (PASS) | **PASS** |
| REQ-CTL-003 | Mandatory | T | TC-CTL-006 (PASS) | **PASS** |
| REQ-CTL-004 | Mandatory | T | TC-CFG-005 (PASS), TC-CTL-003 (PASS) | **PASS** |
| REQ-CTL-005 | Mandatory | T | TC-CTL-004 (PASS) | **PASS** |
| REQ-CTL-006 | Mandatory | T | TC-CTL-005 (PASS) | **PASS** |
| REQ-CTL-007 | Mandatory | T | TC-CTL-008 (PASS) | **PASS** |
| REQ-CTL-008 | Mandatory | T | TC-STM-005 (PASS) | **PASS** |
| REQ-SAF-001 | Mandatory | T | TC-COM-001 (PASS), TC-SAF-001 (PASS) | **PASS** |
| REQ-SAF-002 | Mandatory | T | TC-SAF-001 (PASS), TC-SAF-002 (PASS), TC-SYS-005 (PASS) | **PASS** |
| REQ-SAF-003 | Mandatory | T | TC-SAF-003 (PASS) | **PASS** |
| REQ-SAF-004 | Mandatory | T | TC-SAF-004 (PASS), TC-SYS-003 (PASS) | **PASS** |
| REQ-SAF-005 | Mandatory | T, H | TC-SAF-005 (PASS), TC-HIL-004 (NOT RUN) | **PASS (PC), AWAITING HIL** |
| REQ-SAF-006 | Mandatory | T | TC-SAF-006 (PASS) | **PASS** |
| REQ-SAF-007 | Mandatory | T | TC-SAF-007 (PASS) | **PASS** |
| REQ-SAF-008 | Mandatory | T | TC-CFG-005 (PASS), TC-CTL-004 (PASS), TC-PRF-003 (PASS) | **PASS** |
| REQ-SAF-009 | Mandatory | T | TC-COM-006 (PASS) | **PASS** |
| REQ-PRO-001 | Mandatory | T | TC-PRO-002 (PASS), TC-PRO-003 (PASS), TC-PRO-004 (PASS), TC-PRO-007 (PASS), TC-HST-001 (PASS) | **PASS** |
| REQ-PRO-002 | Mandatory | T | TC-PRO-001 (PASS), TC-PRO-005 (PASS), TC-HST-001 (PASS) | **PASS** |
| REQ-PRO-003 | Mandatory | T | TC-PRO-006 (PASS) | **PASS** |
| REQ-PRO-004 | Mandatory | T | TC-COM-007 (PASS) | **PASS** |
| REQ-PRO-005 | Mandatory | T | TC-COM-006 (PASS) | **PASS** |
| REQ-PRO-006 | Mandatory | T | TC-COM-001 (PASS) | **PASS** |
| REQ-PRO-007 | Mandatory | T | TC-COM-002 (PASS), TC-SYS-001 (PASS) | **PASS** |
| REQ-PRO-008 | Mandatory | T | TC-COM-004 (PASS), TC-COM-005 (PASS) | **PASS** |
| REQ-PRO-009 | Mandatory | T | TC-COM-006 (PASS) | **PASS** |
| REQ-PRO-010 | Mandatory | T | TC-COM-003 (PASS) | **PASS** |
| REQ-PRO-011 | Mandatory | T | TC-NFR-001 (PASS) | **PASS** |
| REQ-TLM-001 | Mandatory | T | TC-TLM-001 (PASS), TC-TLM-004 (PASS), TC-SYS-002 (PASS) | **PASS** |
| REQ-TLM-002 | Mandatory | T | TC-TLM-002 (PASS) | **PASS** |
| REQ-TLM-003 | Mandatory | T | TC-TLM-003 (PASS), TC-DRV-007 (PASS), TC-SYS-003 (PASS) | **PASS** |
| REQ-DRV-001 | Mandatory | T, H | TC-DRV-001 (PASS), TC-DRV-002 (PASS), TC-HIL-002 (NOT RUN) | **PASS (PC), AWAITING HIL** |
| REQ-DRV-002 | Mandatory | T, H | TC-CTL-005 (PASS), TC-DRV-003 (PASS), TC-SYS-004 (PASS), TC-HIL-005 (NOT RUN) | **PASS (PC), AWAITING HIL** |
| REQ-DRV-003 | Mandatory | T | TC-DRV-004 (PASS) | **PASS** |
| REQ-DRV-004 | Mandatory | T | TC-DRV-005 (PASS) | **PASS** |
| REQ-DRV-005 | Mandatory | T | TC-DRV-006 (PASS) | **PASS** |
| REQ-DRV-006 | Mandatory | T | TC-DRV-007 (PASS) | **PASS** |
| REQ-PRF-001 | Mandatory | T | TC-COM-003 (PASS) | **PASS** |
| REQ-PRF-002 | Mandatory | T | TC-SAF-002 (PASS), TC-PRF-004 (PASS), TC-PRF-005 (PASS), TC-SYS-004 (PASS) | **PASS** |
| REQ-PRF-003 | Mandatory | T | TC-PRF-001 (PASS), TC-PRF-007 (PASS) | **PASS** |
| REQ-PRF-004 | Mandatory | T | TC-PRF-002 (PASS), TC-PRF-003 (PASS), TC-PRF-006 (PASS), TC-SYS-002 (PASS) | **PASS** |
| REQ-HST-001 | Mandatory | T | TC-HST-001 (PASS), TC-HST-002 (PASS) | **PASS** |
| REQ-HST-002 | Mandatory | T | TC-HST-003 (PASS), TC-HST-004 (PASS) | **PASS** |
| REQ-HST-003 | Should | T | TC-SYS-001 (PASS) | **PASS** |
| REQ-NFR-001 | Mandatory | T | TC-NFR-001 (PASS) | **PASS** |
| REQ-NFR-002 | Should | H | TC-HIL-003 (NOT RUN) | **NOT VERIFIED** |
| REQ-NFR-003 | Should | H | TC-HIL-006 (NOT RUN) | **NOT VERIFIED** |
| REQ-NFR-004 | Should | H | TC-HIL-002 (NOT RUN) | **NOT VERIFIED** |

## 6. Document ↔ result consistency check

_No discrepancies._

## 7. Observations (from RC-OBS)

| ID | Severity | Status | Found by | Description | Resolution |
|---|---|---|---|---|---|
| OBS-001 | Low | Fixed | Writing RC-SPEC-08 | `rc_core_init` did not check `telemetry_hz > control_hz` in the descriptor (only SET_TELEMETRY checked it) | Added rule V3 to `validate()`; added a check to TC-CFG-002 |
| OBS-002 | Low | Open, tracked in TC-HIL-005 | TC-STM-005 | DC motor in POSITION mode: if the filtered velocity is still large at ENABLE (the shaft was just turned quickly), the PI loop produces a small transient (~0.07 rad on the model) that converges within ~1.2 s. It does not rush back to home | Accepted for 1.0. Consider: on ENABLE, reset the filtered velocity to 0 if its absolute value is abnormally large |
| OBS-003 | Low | Documentation clarified | TC-STM-005 (first version) | Encoders are relative: the first sample after startup is the zero reference. The first version of the test assumed otherwise | Recorded as constraint C-04 in RC-SPEC-01; test steps corrected |
| OBS-004 | Low | Fixed (test) | TC-SYS-005 | The check "a new command clears the timeout flag" was flaky because it read a stale STATUS (telemetry 20 Hz) | The test waits for the next STATUS, up to 0.5 s. Not a product defect |
| OBS-005 | Medium | Open, awaiting HIL | Test plan | The FreeRTOS, Cortex-M and STM32 ports have only been compiled against stub headers (TC-BLD-003), not run on a chip | Perform TC-HIL-001..006 before the 1.0 release |
| OBS-007 | Medium | Fixed | rc_host integration test (TC-HOST-017) with the virtual MCU running in real time | Telemetry set to 25 Hz only produced ~19 Hz when the control tick had jitter: the `last = now` schedule skipped a beat whenever a tick arrived a few µs early. PC tests use a fake clock (perfectly regular ticks) so they did not catch it | Fixed schedule `last += period` + half-tick tolerance; added TC-TLM-004 simulating jitter |
| OBS-006 | Low | Documented | FreeRTOS port review | Calling FreeRTOS APIs before the scheduler starts masks interrupts until the scheduler runs (standard FreeRTOS behaviour). A `HAL_Delay` called after that will hang | `app_start()` initialises the board HAL (which uses `HAL_Delay`) before any FreeRTOS function; noted in `examples/hexapod/main_freertos.c` |

## 8. Remaining items

| ID | Title | Status |
|---|---|---|
| TC-HIL-001 | Nucleo: PING/GET_INFO over the ST-Link VCP | NOT RUN |
| TC-HIL-002 | PCA9685: measure 500/1500/2500 µs pulse widths | NOT RUN |
| TC-HIL-003 | FreeRTOS: 50 Hz control period jitter | NOT RUN |
| TC-HIL-004 | Physical E-stop button cuts power within 1 cycle | NOT RUN |
| TC-HIL-005 | Real motor: encoder direction and PI tuning | NOT RUN |
| TC-HIL-006 | UART under 50 Hz telemetry load for 10 minutes without lost frames | NOT RUN |


# RC-TC — Test case specification

| Document ID | RC-TC | Version | 1.2 | Applies to | robot_core 1.1.0 |
|---|---|---|---|---|---|

The index table in §1 is read by `tools/run_tests.py` to build the report, so the format must be preserved: one test case per row, the ID in the first column, and column 4 listing requirement IDs separated by commas. Details of each test case are in §2 onwards.

**Execution** column:
- `C`: `build/test_rc`
- `PY`: `tools/test_rc_proto.py`
- `E2E`: `tools/test_e2e.py`
- `BLD`: `tools/run_tests.py`
- `HIL`: manual, on hardware

## 1. Index

| ID | Title | Level | Requirements | Execution |
|---|---|---|---|---|
| TC-BLD-001 | GCC build with -Werror (core, tests, virtual MCU) | Build | REQ-GEN-001 | BLD |
| TC-BLD-002 | Clang build with -Werror (core, drivers, profiles, POSIX port) | Build | REQ-GEN-001 | BLD |
| TC-BLD-003 | Embedded ports compile with stub headers (FreeRTOS, Cortex-M, STM32) | Build | REQ-PRT-001, REQ-PRT-003 | BLD |
| TC-BLD-004 | Public headers compile as C++17 | Build | REQ-GEN-004 | BLD |
| TC-BLD-005 | All C tests run under ASan/UBSan without errors | Build | REQ-GEN-005 | BLD |
| TC-BLD-006 | Code scan: no dynamic allocation, no RTOS/vendor API calls in the core | Build | REQ-GEN-002, REQ-GEN-003 | BLD |
| TC-PRO-001 | CRC16-CCITT for the standard check value | Unit | REQ-PRO-002 | C |
| TC-PRO-002 | COBS encode/decode round trip, 254-byte boundary, no zero bytes left | Unit | REQ-PRO-001 | C |
| TC-PRO-003 | COBS in-place decode (in == out) | Unit | REQ-PRO-001 | C |
| TC-PRO-004 | Encoding reports errors on short buffers / bad parameters | Unit | REQ-PRO-001 | C |
| TC-PRO-005 | CRC frame: round trip and bit-flip detection at every position | Unit | REQ-PRO-002 | C |
| TC-PRO-006 | Little-endian writer/reader and overflow detection | Unit | REQ-PRO-003 | C |
| TC-PRO-007 | COBS rejects corrupt data | Unit | REQ-PRO-001 | C |
| TC-NFR-001 | Memory budget and maximum frame size | Unit | REQ-NFR-001, REQ-PRO-011 | C |
| TC-CFG-001 | Init with the sample config: DISABLED, no power output | Integration | REQ-CFG-001, REQ-CFG-005 | C |
| TC-CFG-002 | Reject invalid configs (actuator, mode, limits, rates...) | Integration | REQ-CFG-002 | C |
| TC-CFG-003 | Missing HAL or HAL missing a required function -> RC_ERR_HW | Integration | REQ-CFG-003, REQ-PRT-002 | C |
| TC-CFG-004 | Profile validates its own configuration | Integration | REQ-CFG-004 | C |
| TC-CFG-005 | SET/GET_JOINT_CALIB: applied when not ENABLED, atomic, validated, read back | Integration | REQ-CFG-006, REQ-CTL-004, REQ-SAF-008 | C |
| TC-COM-001 | PING/PONG, PING refreshes the command watchdog | Integration | REQ-PRO-006, REQ-SAF-001 | C |
| TC-COM-002 | GET_INFO returns INFO + JOINT_INFO with correct contents | Integration | REQ-PRO-007 | C |
| TC-COM-003 | Unsupported command/profile command -> UNSUPPORTED | Integration | REQ-PRO-010, REQ-PRF-001 | C |
| TC-COM-004 | Bad frames are counted, the receiver resynchronises | Integration | REQ-PRO-008 | C |
| TC-COM-005 | Oversized frames are dropped, no buffer overflow | Integration | REQ-PRO-008 | C |
| TC-COM-006 | Wrong body length -> PARAM, state unchanged | Integration | REQ-PRO-009, REQ-PRO-005, REQ-SAF-009 | C |
| TC-COM-007 | Payload missing seq is ignored, no reply | Integration | REQ-PRO-004 | C |
| TC-STM-001 | ENABLE: DISABLED -> ENABLED, servos go to home | Integration | REQ-STM-001, REQ-STM-004 | C |
| TC-STM-002 | DISABLE cuts power (servo 0 µs, duty 0) | Integration | REQ-STM-001, REQ-STM-005 | C |
| TC-STM-003 | Motion commands rejected while not ENABLED | Integration | REQ-STM-002 | C |
| TC-STM-004 | Cycle FAULT -> CLEAR_FAULT -> DISABLED -> ENABLED | Integration | REQ-STM-001, REQ-STM-003 | C |
| TC-STM-005 | ENABLE with a feedback actuator starts from the measured position | Integration | REQ-STM-004, REQ-CTL-008 | C |
| TC-CTL-001 | Position joint rate limit (max_vel * dt) | Integration | REQ-CTL-002 | C |
| TC-CTL-002 | Position target clamped to [min_pos, max_pos] | Integration | REQ-CTL-002 | C |
| TC-CTL-003 | direction/offset transform in both directions | Integration | REQ-CTL-004 | C |
| TC-CTL-004 | Reject bad targets; multi-joint commands are atomic | Integration | REQ-CTL-005, REQ-SAF-008 | C |
| TC-CTL-005 | VELOCITY <-> POSITION mode switch without a jump | Integration | REQ-CTL-006, REQ-DRV-002 | C |
| TC-CTL-006 | Velocity clamped to ±max_vel and effort to ±1 | Integration | REQ-CTL-003 | C |
| TC-CTL-007 | spin_once keeps the rate, no catch-up burst after a delay | Integration | REQ-CTL-001 | C |
| TC-CTL-008 | State estimation for open-loop actuators | Integration | REQ-CTL-007 | C |
| TC-SAF-001 | Command loss (HOLD): hold position mid-move, auto-recover | Integration | REQ-SAF-001, REQ-SAF-002 | C |
| TC-SAF-002 | Command loss (HOLD): velocity joints go to 0 | Integration | REQ-SAF-002, REQ-PRF-002 | C |
| TC-SAF-003 | Command loss (DISABLE): enter FAULT, requires CLEAR_FAULT | Integration | REQ-SAF-003, REQ-STM-003 | C |
| TC-SAF-004 | Software E-stop: cut power, send STATUS immediately | Integration | REQ-SAF-004 | C |
| TC-SAF-005 | Hardware E-stop: react within 1 cycle, block CLEAR while pressed | Integration | REQ-SAF-005, REQ-STM-003 | C |
| TC-SAF-006 | Cannot ENABLE while the E-stop button is pressed | Integration | REQ-SAF-006 | C |
| TC-SAF-007 | Driver write error -> FAULT DRIVER, all actuators disabled | Integration | REQ-SAF-007 | C |
| TC-TLM-001 | Telemetry at the right rate and format | Integration | REQ-TLM-001 | C |
| TC-TLM-002 | SET_TELEMETRY: off, change rate, reject > control_hz | Integration | REQ-TLM-002 | C |
| TC-TLM-003 | ADC sensor values (scale) and GPIO (active low) | Integration | REQ-TLM-003 | C |
| TC-TLM-004 | Telemetry keeps its rate when the control period has jitter | Integration | REQ-TLM-001 | C |
| TC-DRV-001 | Servo: linear angle -> pulse width mapping, clamped at limits | Unit | REQ-DRV-001 | C |
| TC-DRV-002 | Servo: POSITION mode only, no pulses when disabled | Unit | REQ-DRV-001 | C |
| TC-DRV-003 | DC + encoder: PI velocity tracking error <= 5% after 2 s | Integration | REQ-DRV-002 | C |
| TC-DRV-004 | DC: 32-bit encoder wrap-around and reversed encoder | Unit | REQ-DRV-003 | C |
| TC-DRV-005 | Open-loop DC: duty = v/max_vel, no encoder needed | Unit | REQ-DRV-004 | C |
| TC-DRV-006 | DC: IN1/IN2 direction pins, duty clamping, off goes to 0 | Unit | REQ-DRV-005 | C |
| TC-DRV-007 | ADC (scale/offset) and GPIO sensors; missing HAL -> HW | Unit | REQ-DRV-006, REQ-PRT-002, REQ-TLM-003 | C |
| TC-PRF-001 | IK/FK round trip on a point grid, error <= 0.1 mm | Unit | REQ-PRF-003 | C |
| TC-PRF-002 | FOOT_TARGETS: joint targets = IK, foot reaches the right spot | Integration | REQ-PRF-004 | C |
| TC-PRF-003 | Atomic FOOT_TARGETS: one bad leg -> no leg changes | Integration | REQ-PRF-004, REQ-SAF-008 | C |
| TC-PRF-004 | Differential drive: straight-line and spin-in-place kinematics | Integration | REQ-PRF-002 | C |
| TC-PRF-005 | Differential drive: saturation keeps the wheel ratio, clamps v/w | Integration | REQ-PRF-002 | C |
| TC-PRF-006 | IK valid but beyond joint limits -> RANGE | Integration | REQ-PRF-004 | C |
| TC-PRF-007 | IK rejects NaN input, too close, too far | Unit | REQ-PRF-003 | C |
| TC-HST-001 | Python CRC16 and COBS match the spec | Host | REQ-HST-001, REQ-PRO-001, REQ-PRO-002 | PY |
| TC-HST-002 | Python frames byte-identical to C firmware frames | Host | REQ-HST-001 | PY |
| TC-HST-003 | Decoding MCU -> host messages | Host | REQ-HST-002 | PY |
| TC-HST-004 | FrameSplitter drops bad frames and resynchronises | Host | REQ-HST-002 | PY |
| TC-SYS-001 | Hexapod over serial: robot identification (INFO, JOINT_INFO, PING) | System | REQ-PRT-004, REQ-PRO-007, REQ-HST-003 | E2E |
| TC-SYS-002 | Hexapod over serial: foot control, read back via telemetry | System | REQ-PRT-004, REQ-PRF-004, REQ-TLM-001, REQ-STM-002 | E2E |
| TC-SYS-003 | Hexapod over serial: sensors and E-stop | System | REQ-TLM-003, REQ-SAF-004 | E2E |
| TC-SYS-004 | Differential drive over serial: wheel velocity tracking | System | REQ-PRF-002, REQ-DRV-002 | E2E |
| TC-SYS-005 | Differential drive over serial: stops by itself when the host stops sending | System | REQ-SAF-002 | E2E |
| TC-HIL-001 | Nucleo: PING/GET_INFO over the ST-Link VCP | Hardware | REQ-PRT-003 | HIL |
| TC-HIL-002 | PCA9685: measure 500/1500/2500 µs pulse widths | Hardware | REQ-NFR-004, REQ-DRV-001 | HIL |
| TC-HIL-003 | FreeRTOS: 50 Hz control period jitter | Hardware | REQ-NFR-002, REQ-CTL-001 | HIL |
| TC-HIL-004 | Physical E-stop button cuts power within 1 cycle | Hardware | REQ-SAF-005 | HIL |
| TC-HIL-005 | Real motor: encoder direction and PI tuning | Hardware | REQ-DRV-002 | HIL |
| TC-HIL-006 | UART under 50 Hz telemetry load for 10 minutes without lost frames | Hardware | REQ-NFR-003 | HIL |

## 2. Build / static (BLD)

**TC-BLD-001.** Delete `build/`, build `build/test_rc` and `build/rc_sim` with GCC using `-std=c11 -Wall -Wextra -Werror -Wshadow -Wdouble-promotion -Wstrict-prototypes -Wundef`. *Expected:* exit code 0.

**TC-BLD-002.** Use Clang to compile `src/ drivers/ profiles/ ports/posix/` with the same flags. *Expected:* exit code 0. If the machine has no Clang, record NOT RUN.

**TC-BLD-003.** Run `make check-ports`: compile `osal_freertos.c`, `osal_cortexm.c`, `hal_stm32.c`, `main_freertos.c`, `main_baremetal.c` against the stub headers in `tests/stubs/`. *Expected:* no errors, no warnings. *Note:* only checks syntax and types, not on-chip behaviour.

**TC-BLD-004.** Compile a C++17 file that includes every public header with `-Wall -Wextra -Werror`. *Expected:* exit code 0.

**TC-BLD-005.** Run `build/test_rc` (built with `-fsanitize=address,undefined`). *Expected:* exit code 0 and stderr contains neither `runtime error` nor `AddressSanitizer`.

**TC-BLD-006.** Scan `src/ drivers/ profiles/`. *Expected:* no `malloc|calloc|realloc|free(`; no includes of `FreeRTOS.h`, `task.h`, `stm32*`, `main.h`, `pthread.h`.

## 3. Protocol (PRO, NFR) — `tests/test_protocol.c`

| ID | Preconditions / data | Steps | Expected result |
|---|---|---|---|
| TC-PRO-001 | `"123456789"`, empty string | Call `rc_crc16` | `0x29B1`; the empty string gives `0xFFFF` |
| TC-PRO-002 | Lengths 1, 2, 253, 254, 255, 256, 508, 509, 600; random data / no zeros / all zeros | Encode then decode | Output contains no 0x00; length ≤ n + n/254 + 2; decoding returns the original data |
| TC-PRO-003 | Lengths 1..600 in steps of 37, ~25% zero bytes | Encode, decode with in == out | Restored correctly |
| TC-PRO-004 | 300 bytes into a 100-byte buffer; 200-byte payload into a 100-byte frame; empty payload; NULL pointers | Call encode | All return 0 |
| TC-PRO-005 | 5-byte payload containing zeros | Frame it; decode; flip bit 0x40 in each byte; 2-byte frame | Frame ends with a single 0x00; round trip correct; every bit-flipped copy is rejected; too-short frame rejected |
| TC-PRO-006 | Writer with capacity 7 | Write u8, u16, f32, then 1 more byte; read back | Little-endian; the `err` flag is set on overflow and `len` is unchanged; the reader returns the right values and sets `err` on over-read |
| TC-PRO-007 | COBS strings with an embedded 0, a truncated block, code 0, a too-small output buffer | Call decode | Return 0; a valid string returns exactly 4 bytes |
| TC-NFR-001 | Default configuration | Measure `sizeof(rc_robot_t)`; compute the largest JOINT_STATE; encode an `RC_MAX_PAYLOAD` payload with no zero bytes | ≤ 2048 bytes; JOINT_STATE ≤ `RC_MAX_PAYLOAD`; frame ≤ `RC_MAX_FRAME` and decodes back to the full length |

## 4. Configuration and communication (CFG, COM) — `tests/test_config_comm.c`

| ID | Preconditions | Steps | Expected result |
|---|---|---|---|
| TC-CFG-001 | Simulated HAL | Init hexapod, run 5 cycles; init diffdrive, run 5 cycles | `RC_OK`, DISABLED, no faults; 18 servo channels at 0 µs; targets = home; wheel duty = 0. The same core runs two different kinds of robot |
| TC-CFG-002 | `mini_servo` configuration | Break one item at a time: 2 joints share an actuator; actuator 5; VELOCITY mode on a servo; home 3.0; max_vel 0; min > max; control_hz 0; telemetry_hz 101; num_joints 33; NULL ops; NULL desc/r | PARAM for every item, except the unsupported mode which gives UNSUPPORTED |
| TC-CFG-003 | — | Init with HAL = NULL; with a HAL missing `pwm_set_pulse_us`; with a complete HAL | HW, HW, OK |
| TC-CFG-004 | — | Hexapod with a leg pointing to joint 99 or NULL profile_cfg; diffdrive with a wheel in POSITION mode or wheel_radius 0 | All PARAM |
| TC-CFG-005 | Hexapod; then `mini_dc` (encoder 100 counts/rad) | Read the initial values; SET_JOINT_CALIB joint 0 → (−1, 0.2) while DISABLED; ENABLE, 1 cycle; same values while ENABLED; (−1, 0.3) while ENABLED; DISABLE; 2 entries with one joint 40; direction 2; NaN; n = 0; short body; GET_JOINT_CALIB. `mini_dc`: encoder at 1.2 rad, set (−1, 0.5), 1 cycle. New `rc_core_init` | Descriptor values; OK and applied; servo pulse = mapping(−home + 0.2); OK; STATE, unchanged; PARAM ×5 and nothing changed; JOINT_CALIB with 18 entries, same seq, no ACK, joint 0 = (−1, 0.2), joint 2 = (1, π/2); position read back = −(1.2 − 0.5); descriptor values again |
| TC-COM-001 | Hexapod | PING; ENABLE; for 3 s send only a PING every 300 ms | PONG with the right seq, proto = 1, no ACK; no CMD_TIMEOUT flag |
| TC-COM-002 | Hexapod | GET_INFO | INFO: proto 1, 18 joints, 2 sensors, 50 Hz, "hexapod", "legged"; all 18 JOINT_INFO; JOINT_INFO #2 = "L1_tibia", [−2.6, −0.3], 3.0; every reply carries the command's seq |
| TC-COM-003 | Hexapod ENABLED; mini (counting profile); mini (joint_direct) | Type 0x7F, 0x80; PROFILE_CMD cmd 77; PROFILE_CMD when the profile has no on_command; JOINT_TARGETS with joint_direct | UNSUPPORTED for the unknown commands; JOINT_TARGETS OK |
| TC-COM-004 | Hexapod | Send garbage containing 0x00; garbage without 0x00 then 0x00 + PING; 5 rounds alternating garbage and PING | Each garbage chunk adds 1 to `rx_bad`; "00 00" is not counted; every PING is answered |
| TC-COM-005 | Hexapod | Send `RC_MAX_FRAME + 50` non-zero bytes, then 0x00, then PING | `rx_bad` +1; `rx_len = 0`, overflow flag cleared; PING is answered |
| TC-COM-006 | Hexapod ENABLED | JOINT_TARGETS claiming n = 2 with only 1 entry; ENABLE missing its body; PROFILE_CMD missing cmd; 1-byte SET_TELEMETRY; FOOT_TARGETS with the wrong length | All PARAM; ACK carries the right seq; robot stays ENABLED |
| TC-COM-007 | Hexapod | Frame with a valid CRC and a 1-byte payload | No reply; `rx_ok` = 1 |

## 5. State machine, control, safety, telemetry — `tests/test_control_safety.c`

| ID | Preconditions | Steps | Expected result |
|---|---|---|---|
| TC-STM-001 | Hexapod | ENABLE; 1 cycle; second ENABLE | ENABLED; each channel's pulse = mapping(`dir·home + offset`); the second ENABLE returns OK |
| TC-STM-002 | Hexapod ENABLED; diffdrive running at 0.4 m/s | DISABLE | DISABLED; 18 channels at 0 µs and staying 0 in later cycles; wheel duty 0 immediately |
| TC-STM-003 | Hexapod and diffdrive in DISABLED | JOINT_TARGETS, FOOT_TARGETS, TWIST | All STATE; targets unchanged |
| TC-STM-004 | Hexapod ENABLED | ESTOP; ENABLE; JOINT_TARGETS; DISABLE; CLEAR_FAULT; ENABLE | FAULT; STATE; STATE; OK but still FAULT; DISABLED with flags = 0; ENABLED |
| TC-STM-005 | `mini_dc` (encoder 100 counts/rad, home 0) | 1 cycle (take the reference); set encoder = 150 (turned by hand while disabled); 3 cycles; ENABLE; 200 cycles | Measured position = 1.5 while still disabled; after ENABLE setpoint = target = 1.5; position never drops below 1.3 and converges to 1.5 ± 0.02 |
| TC-CTL-001 | Hexapod ENABLED, 50 Hz, max_vel 3 | Target 0.5; observe after 1, 5, 15 cycles; change target to −0.5; 1 cycle | 0.06; 0.30; 0.5 (no overshoot); 0.44 |
| TC-CTL-002 | Hexapod ENABLED | Coxa → 5.0, run 50 cycles; tibia → 0.0 | Target clamped to 0.8 and setpoint stops at 0.8; tibia clamped to −0.3 |
| TC-CTL-003 | Hexapod ENABLED, 1 cycle | Compare L1/R1 femur and tibia pulses; read back the R1 joint state | L1 femur ↔ 0.3; L1 tibia ↔ −1.9 + π/2; R1 femur ↔ −0.3; R1 tibia ↔ 1.9 − π/2; R1 state = (0.3, −1.9) |
| TC-CTL-004 | Hexapod ENABLED | Joint 40; mode 7; NaN; Inf; VELOCITY on a servo; 2-entry command (1 invalid); 2 valid entries | PARAM ×4, UNSUPPORTED; joint 0 unchanged; then both joints receive their targets |
| TC-CTL-005 | `mini_dc` ENABLED | VELOCITY 2.0 for 1 s; then POSITION = current position; 1 s | On mode change setpoint = 0; velocity 2.0 ± 0.1; back in POSITION setpoint = current position; velocity returns to ~0 |
| TC-CTL-006 | `mini_dc` ENABLED, joint max_vel 8 | VELOCITY ±50; EFFORT 3 | Targets ±8; effort target 1 |
| TC-CTL-007 | `mini_servo` 100 Hz | Call `spin_once` 1000 times, +1 ms each; then stall 1 s and run another 100 ms | 99–101 cycles; after the stall ≤ 12 cycles (no catch-up burst) |
| TC-CTL-008 | Hexapod ENABLED | Target 0.6, 3 cycles; 20 cycles | `state.position = setpoint`, `velocity = 3.0`; then velocity = 0 |
| TC-SAF-001 | Hexapod ENABLED, 500 ms timeout HOLD | Target −0.8 (20 cycles); target 0.8; 24 cycles; 3 cycles; 10 cycles; new command; 20 cycles | No timeout at 480 ms; at 540 ms the flag is set, still ENABLED, setpoint < 0.79 and stationary, servo still pulsing; the new command clears the flag and reaches 0.8 |
| TC-SAF-002 | Diffdrive ENABLED and moving | Stop commands for 400 ms; another 1 s | CMD_TIMEOUT flag, ENABLED, wheel targets = 0; measured velocity back to 0 ± 0.5 |
| TC-SAF-003 | Diffdrive, DISABLE policy | Drive, stop commands for 400 ms; TWIST; ENABLE; CLEAR_FAULT; ENABLE | FAULT + CMD_TIMEOUT, duty 0; TWIST STATE; ENABLE STATE; OK; OK |
| TC-SAF-004 | Hexapod ENABLED | ESTOP; 5 cycles | FAULT + ESTOP_SW; 18 channels at 0 µs; STATUS (state 2, ESTOP_SW bit) sent immediately along with the ACK; pulses stay 0 |
| TC-SAF-005 | Diffdrive ENABLED and moving | Press the button; 1 cycle; CLEAR_FAULT; release the button; 1 cycle; CLEAR_FAULT; ENABLE | FAULT + ESTOP_HW after 1 cycle, duty 0; STATE; still FAULT; OK; OK |
| TC-SAF-006 | Diffdrive DISABLED, button pressed | ENABLE | STATE; FAULT + ESTOP_HW; duty 0 |
| TC-SAF-007 | `mini_servo`, actuator 1 with a flag-controlled failing `write` | ENABLE; 2 cycles; enable the failure; 1 cycle | FAULT + DRIVER; both servos at 0 µs |
| TC-TLM-001 | Hexapod, telemetry 10 Hz | 50 cycles (1 s) | 9–11 JOINT_STATE (18 joints, 151 bytes); as many STATUS as JOINT_STATE (13 bytes); twice as many SENSOR_DATA |
| TC-TLM-002 | Hexapod | SET_TELEMETRY 0, 1 s; 25 Hz, 1 s; 51 Hz | No JOINT_STATE; 24–26 JOINT_STATE; RANGE |
| TC-TLM-004 | Hexapod 50 Hz, SET_TELEMETRY 25 | 500 cycles, each 20 ms ± up to 1.5 ms | 245–255 JOINT_STATE in 10 s (rate not lowered by jitter) |
| TC-TLM-003 | Hexapod; ADC0 = 0.5; GPIO0 = 0, GPIO1..5 = 1 | 5 cycles, decode SENSOR_DATA | Sensor 0: 1 value 6.6; sensor 1: 6 values [1, 0, 0, 0, 0, 0] |

## 6. Drivers — `tests/test_drivers.c`

| ID | Preconditions | Steps | Expected result |
|---|---|---|---|
| TC-DRV-001 | Servo channel 3, 1000–2000 µs, ±1 rad | Init; enable; write −1, 0, 0.5, 1, 5, −5; init with max_us < min_us | 0 µs after init; 1000, 1500, 1750, 2000, 2000, 1000; PARAM |
| TC-DRV-002 | Servo channel 4 | Check `modes`, `read`; write VELOCITY; write before enable; enable; write 0; disable | POSITION only, `read` NULL; UNSUPPORTED; 0 µs; 0 µs; 1500; 0 |
| TC-DRV-003 | Diffdrive ENABLED, motor model | TWIST 0.5 m/s for 2 s | Both wheel velocities = 15.15 ± 5%; turned > 10 rad |
| TC-DRV-004 | DC channel 2, 100 counts/rad, filter = 1 | Encoder = INT32_MAX − 50; update; +100 (wrap); update; −300; update. DC channel 3 with reversed encoder: +50 | 0; 1.0 rad, 100 rad/s; −2.0 rad; reversed channel: −0.5 rad |
| TC-DRV-005 | Open-loop DC channel 4, max_vel 30, no encoder | Init with the encoder ops; init open-loop; check modes/read; VELOCITY 15; EFFORT −0.25 | PARAM; OK; no POSITION, `read` NULL; duty 0.5, forward; duty 0.25, reverse |
| TC-DRV-006 | Open-loop DC channel 6, IN1 = 6, IN2 = 7 | Init; VELOCITY 15 before enable; enable; −15; EFFORT 2; disable | Duty 0; still 0; IN1 = 1, IN2 = 0; IN1 = 0, IN2 = 1, duty 0.5; duty 1.0 (clamped); duty 0 |
| TC-DRV-007 | ADC channel 2, scale 10, offset −1; GPIO pins 8, 9, 10 | ADC = 0.25; read with max 0; GPIO = 1, 0, 1, read with max 8 then max 2; HAL missing `adc_read` | 1.5; 0 values; [1, 0, 1]; 2 values; HW |

## 7. Profiles — `tests/test_profiles.c`

| ID | Preconditions | Steps | Expected result |
|---|---|---|---|
| TC-PRF-001 | Leg L1 = 0.03, L2 = 0.06, L3 = 0.09 | Grid x 0.04..0.16, y −0.06..0.06, z −0.12..0.04; IK then FK | ≥ 50 valid points; error ≤ 1e-4 m; tibia ∈ [−π, 0] |
| TC-PRF-002 | Hexapod ENABLED | FOOT leg 0 (0.10, 0.02, −0.08); 100 cycles; FOOT leg 3 to the same point | Joint targets = IK; FK of the state = target point ± 0.1 mm; leg 3 gets the same joint angles |
| TC-PRF-003 | Hexapod ENABLED | Leg 0 to (0.5, 0, 0); leg 9; 2-leg command (leg 1 out of reach); n = 0 | RANGE; PARAM; RANGE with all 18 targets unchanged; PARAM |
| TC-PRF-004 | Diffdrive | Kinematics function with (0.5, 0) and (0, 2); the corresponding TWISTs; TWIST NaN | Wheels = 15.15 both; ∓4.85; corresponding targets; PARAM |
| TC-PRF-005 | Diffdrive ENABLED | TWIST (0.8, 4); (5, 0); (0, −50) | Right wheel = 28 (max_vel), left/right ratio preserved; v clamped to 0.8; w clamped to −4 |
| TC-PRF-006 | Hexapod ENABLED | Point (0.05, 0.08, −0.08): IK valid but coxa ≈ 1.01 > 0.8 | FOOT_TARGETS returns RANGE, joints unchanged |
| TC-PRF-007 | Leg as in TC-PRF-001 | IK with NaN; a point too close; a point at the fully-extended boundary; NULL leg | PARAM; RANGE; RANGE; PARAM |

## 8. Host library — `tools/test_rc_proto.py`

| ID | Steps | Expected result |
|---|---|---|
| TC-HST-001 | `crc16("123456789")`; COBS round trip as in TC-PRO-002 | 0x29B1; restored correctly, no zero bytes |
| TC-HST-002 | Build ping, joints, twist, feet frames; compare with `build/vectors.txt` generated by the C tests | Byte-identical |
| TC-HST-003 | Decode an ACK generated by C; self-built JOINT_STATE, STATUS, SENSOR_DATA, JOINT_CALIB; build SET_JOINT_CALIB | Correct fields; correct fault flag names; expected bytes |
| TC-HST-004 | Stream: good frame + garbage + good frame, split at arbitrary positions | 2 good frames, 1 bad frame; correct contents |

## 9. System — `tools/test_e2e.py`

Common preconditions: `build/rc_sim` is built; the virtual MCU runs in real time, connected via a pty; the host uses `RobotLink`.

| ID | Steps | Expected result |
|---|---|---|
| TC-SYS-001 | Start `rc_sim hexapod`; GET_INFO; PING | Correct name/profile, 18 JOINT_INFO, PONG proto 1 |
| TC-SYS-002 | FOOT before enable; ENABLE; FOOT for 2 legs; wait 0.8 s; read telemetry | The first is rejected with STATE; the 3 joints of leg 0 match the IK angles ± 1e-3; ENABLED |
| TC-SYS-003 | Read SENSOR_DATA; ESTOP; CLEAR_FAULT; ENABLE | Battery = 7.26 V; 6 switches = 0; FAULT + ESTOP_SW; ENABLE succeeds again |
| TC-SYS-004 | Start `rc_sim diffdrive`; ENABLE; TWIST 0.3 m/s every 50 ms for 1.5 s | Both wheel velocities = 9.09 ± 10% |
| TC-SYS-005 | Stop sending for 0.6 s; then send TWIST again | CMD_TIMEOUT, still ENABLED, velocity < 1 rad/s; the flag clears itself |

## 10. Hardware (HIL) — manual

Common setup: Nucleo-F446RE flashed with `examples/hexapod/main_freertos.c` (HIL-001..004, 006) or `examples/diffdrive/main_baremetal.c` (HIL-005). Power the servos/motors separately, with current limiting. The robot is raised on a stand, legs/wheels off the ground.

| ID | Steps | Expected result |
|---|---|---|
| TC-HIL-001 | `rc_cli.py -p <VCP> info`; repeat `ping` 100 times | Correct INFO; 100/100 PONG; `rx_bad` = 0 |
| TC-HIL-002 | Logic analyzer on PCA9685 channel 0; command the corresponding joint to 500, 1500, 2500 µs; calibrate `PCA_PERIOD_US` if needed | Period 20 ms ± 2%; pulse width ± 10 µs after calibration |
| TC-HIL-003 | Toggle a GPIO at the start of `rc_core_control_tick`; measure 1000 cycles with 50 Hz telemetry | Period 20 ms, jitter ≤ 1 ms |
| TC-HIL-004 | Robot ENABLED and moving; press the E-stop button; measure from the button edge until the servo pulse/duty reaches 0 | ≤ 20 ms (1 cycle); STATUS reports ESTOP_HW; CLEAR_FAULT is rejected while the button is held |
| TC-HIL-005 | `jvel 0 5`: check the direction of rotation and the sign of the measured velocity; tune `vel_kp/ki` until the velocity tracks | Correct sign; steady-state error ≤ 5%, overshoot ≤ 20% |
| TC-HIL-006 | `set_telemetry 50`, 921600 baud, send TWIST/FOOT every 50 ms for 10 minutes | MCU `rx_bad` = 0; the host records no bad frames |

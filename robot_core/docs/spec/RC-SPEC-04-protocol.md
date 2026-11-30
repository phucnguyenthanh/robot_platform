# RC-SPEC-04 — Host ↔ MCU communication protocol (ICD)

| Document ID | RC-SPEC-04 | Version | 1.2 | Protocol version | 1 (`RC_PROTOCOL_VERSION`) |
|---|---|---|---|---|---|

## 1. Physical layer

- Bidirectional, full-duplex byte stream: UART or USB CDC.
- 921600 baud, 8N1, no flow control recommended. With the ST-Link VCP on a Nucleo, try 115200 first.
- The protocol does not depend on the baud rate.

## 2. Framing layer

### 2.1 Format

```
on the wire:   COBS( payload ‖ CRC16_lo ‖ CRC16_hi ) ‖ 0x00
```

| Component | Description |
|---|---|
| CRC16 | CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no input/output reflection, no final XOR. Computed over the payload. The check value for `"123456789"` is `0x29B1` |
| COBS | Encoding that removes every 0x00 byte. Blocks hold at most 254 data bytes (code 0xFF). The encoder always starts a new block after a 0xFF code, even at the end of the data (leaving a redundant trailing 0x01 byte, which still decodes correctly) |
| 0x00 | Frame delimiter byte |

### 2.2 Sizes

| Constant | Default value | Formula |
|---|---|---|
| `RC_MAX_PAYLOAD` | 264 | `8 + RC_MAX_JOINTS · 8` |
| `RC_MAX_FRAME` | 269 | `RC_MAX_PAYLOAD + 2 + (RC_MAX_PAYLOAD + 2)/254 + 2` |

### 2.3 Reception and synchronisation

- The receiver accumulates non-zero bytes in `rx_buf`. On 0x00 it decodes what has been accumulated (if anything).
- Corrupt frames (bad COBS, bad CRC, too short) are counted in `rx_frames_bad` and discarded.
- If the accumulated data exceeds `RC_MAX_FRAME`, the receiver marks an overflow, discards everything up to the next 0x00, and counts it in `rx_frames_bad`.
- Two consecutive 0x00 bytes are not a frame and are not counted.
- **Recommendation for hosts:** send a single 0x00 byte before the first frame after opening the port, to flush leftover garbage.
- Each call to `rc_core_poll_comm` reads at most 8 × `RC_COMM_CHUNK` bytes, so it never hogs the CPU.

## 3. Payload

```
[type:u8][seq:u8][body ...]
```

- Numeric types: `u8, u16, u32, i8, f32`, all **little-endian**; `f32` is IEEE-754 binary32.
- `str` = `len:u8` + `len` bytes of UTF-8 (truncated at 255).
- `seq` is chosen freely by the host (usually incrementing and wrapping). The MCU replies with the **same seq**. Messages the MCU sends on its own (telemetry) use the MCU's own counter.
- Payloads < 2 bytes are ignored without a reply (REQ-PRO-004).

## 4. Message catalogue

### 4.1 Host → MCU

| Type | Name | Body | Reply | State condition | Refreshes watchdog |
|---|---|---|---|---|---|
| 0x01 | PING | — | PONG | any state | yes |
| 0x02 | ENABLE | `on:u8` (0 = off) | ACK | on: must not be in FAULT | on successful enable |
| 0x03 | JOINT_TARGETS | `n:u8`, then `n × (joint:u8, mode:u8, value:f32)` | ACK | ENABLED | on success |
| 0x04 | PROFILE_CMD | `cmd:u8`, `data...` (profile-specific, RC-SPEC-06) | ACK | ENABLED | on success |
| 0x05 | SET_TELEMETRY | `hz:u16` (0 = off, ≤ `control_hz`) | ACK | any state | no |
| 0x06 | ESTOP | — | STATUS then ACK | any state | no |
| 0x07 | CLEAR_FAULT | — | ACK | any state | no |
| 0x08 | GET_INFO | — | INFO + n × JOINT_INFO | any state | no |
| 0x09 | SET_JOINT_CALIB | `n:u8` (≥ 1), then `n × (joint:u8, direction:i8 = ±1, offset:f32)` | ACK | not ENABLED, unless every value is unchanged | no |
| 0x0A | GET_JOINT_CALIB | — | JOINT_CALIB | any state | no |

### 4.2 MCU → Host

| Type | Name | Body | When |
|---|---|---|---|
| 0x80 | ACK | `seq_echo:u8, err:i8` (codes in §5) | reply to a command |
| 0x81 | PONG | `proto_ver:u8, uptime_ms:u32` | reply to PING |
| 0x82 | STATUS | `state:u8, faults:u16, rx_ok:u32, rx_bad:u32` | telemetry; immediately on E-stop |
| 0x83 | JOINT_STATE | `t_ms:u32, n:u8, n × (pos:f32, vel:f32)` | telemetry |
| 0x84 | SENSOR_DATA | `t_ms:u32, n:u8, n × (idx:u8, k:u8, k × f32)` — version 1.0 always sends n = 1, one frame per sensor | telemetry |
| 0x85 | INFO | `proto_ver:u8, n_joints:u8, n_sensors:u8, control_hz:u16, name:str, profile:str` | reply to GET_INFO |
| 0x86 | JOINT_INFO | `idx:u8, mode:u8, min:f32, max:f32, max_vel:f32, name:str` | reply to GET_INFO |
| 0x87 | JOINT_CALIB | `n:u8, n × (direction:i8, offset:f32)` — every joint, in index order | reply to GET_JOINT_CALIB |

`state`: 0 = DISABLED, 1 = ENABLED, 2 = FAULT.
`faults` (bitmask): bit0 ESTOP_HW, bit1 ESTOP_SW, bit2 CMD_TIMEOUT, bit3 DRIVER.

Telemetry: fixed send schedule (`last += period`, with a tolerance of half a control period, so jitter does not lower the rate); every `1/telemetry_hz` period the MCU sends, in order, JOINT_STATE, STATUS, then SENSOR_DATA for each sensor. The whole group shares one seq.

## 5. ACK error codes and validation rules

| err | Name | Used when |
|---|---|---|
| 0 | OK | Success |
| −1 | PARAM | Wrong body length; joint/leg/mode index out of range; NaN/Inf value; n = 0 in FOOT_TARGETS or SET_JOINT_CALIB; direction other than ±1 |
| −2 | RANGE | Valid value that cannot be carried out: leg out of reach, IK beyond joint limits, telemetry > control_hz |
| −3 | STATE | Wrong state: motion command before ENABLED; ENABLE while in FAULT; CLEAR_FAULT while the E-stop button is still pressed; SET_JOINT_CALIB changing a value while ENABLED |
| −4 | HW | Driver reports an error on ENABLE |
| −7 | UNSUPPORTED | Unknown type; the profile has no such command; the actuator does not support the mode |

General rules:
- **Atomic** (REQ-SAF-008): JOINT_TARGETS, FOOT_TARGETS and SET_JOINT_CALIB validate every entry first, then apply all of them.
- **No side effects** (REQ-SAF-009): a rejected command changes no state or target.
- Values beyond joint limits in JOINT_TARGETS are **clamped**, not rejected. FOOT_TARGETS **rejects** them (RANGE), because clamping individual joints would move the foot away from the requested point.

## 6. Reference host library

`tools/rc_proto.py` is the reference host-side implementation:

- Produces frames byte-identical to the firmware (REQ-HST-001). This is checked against vectors generated by the C tests.
- `FrameSplitter` splits the byte stream and resynchronises (REQ-HST-002).
- `RobotLink(port)`: `port` is a port name (uses pyserial) or an object with `read/write/close` (REQ-HST-003). The functions `ping, get_info, enable, set_joints, twist, feet, set_telemetry, estop, clear_fault` raise `RobotError` when the MCU rejects the command or does not reply within `timeout`.

## 7. Frame examples

| Description | Payload (hex) | Frame on the wire (hex) |
|---|---|---|
| PING seq 1 | `01 01` | `05 01 01 1f 3e 00` |
| JOINT_TARGETS seq 7: joint 0 → 0.5, joint 5 → −1.25 (POSITION) | `03 07 02 00 00 00 00 00 3f 05 00 00 00 a0 bf` | `04 03 07 02 01 01 01 01 03 3f 05 01 01 05 a0 bf 09 8c 00` |
| PROFILE_CMD seq 9: TWIST v = 0.3, w = −0.2 | `04 09 01 9a 99 99 3e cd cc 4c be` | `0e 04 09 01 9a 99 99 3e cd cc 4c be 62 3f 00` |

## 8. Versioning

Any change to the message format that is not backward compatible MUST increment `RC_PROTOCOL_VERSION`. Hosts SHOULD check `proto_ver` in PONG/INFO before sending commands.

New message types are backward compatible and do not change the version: SET_JOINT_CALIB, GET_JOINT_CALIB and JOINT_CALIB (robot_core 1.1.0) are simply never sent by older hosts, and older firmware answers SET_JOINT_CALIB with UNSUPPORTED.

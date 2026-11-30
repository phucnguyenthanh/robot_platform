# RC-SPEC-07 — Safety and state machine

| Document ID | RC-SPEC-07 | Version | 1.0 | Applies to | robot_core 1.1.0 |
|---|---|---|---|---|---|

## 1. Principles

1. **Safe by default:** start in DISABLED, output no power.
2. **Stop on failure:** every fault leads to a power cut or a soft stop, never to continuing an old command.
3. **Deliberate recovery:** leaving FAULT requires a CLEAR_FAULT command followed by ENABLE; never automatic.
4. **Limits always apply:** every target, whether from the host or a profile, goes through the core's clamping and rate-limiting step.

## 2. State machine

```
                 ENABLE(1) ok
   ┌──────────┐ ─────────────► ┌──────────┐
   │ DISABLED │                │ ENABLED  │
   └──────────┘ ◄───────────── └──────────┘
     ▲      │     ENABLE(0)         │
     │      │                       │ ESTOP / HW E-stop / driver error /
     │      │ ESTOP, HW E-stop      │ timeout (DISABLE policy)
     │      ▼                       ▼
     │   ┌──────────────────────────────┐
     └───│            FAULT             │
CLEAR_FAULT (E-stop button released)    │
         └──────────────────────────────┘
```

| From | Event | Condition | To | Action |
|---|---|---|---|---|
| DISABLED | ENABLE(1) | E-stop not pressed; every driver `enable(true)` OK | ENABLED | Initialise setpoints (§3), refresh the watchdog, clear the CMD_TIMEOUT flag |
| DISABLED | ENABLE(1) | E-stop pressed | FAULT | ESTOP_HW flag; ACK STATE |
| DISABLED | ENABLE(1) | a driver fails | FAULT | Disable every actuator, DRIVER flag; ACK HW |
| ENABLED | ENABLE(0) | — | DISABLED | `on_stop`, disable every actuator |
| ENABLED | ENABLE(1) | — | ENABLED | Do nothing; ACK OK |
| ENABLED | timeout, HOLD | — | ENABLED | Soft stop (§4), CMD_TIMEOUT flag |
| ENABLED | timeout, DISABLE | — | FAULT | E-stop with the CMD_TIMEOUT flag |
| * | ESTOP | — | FAULT | E-stop with the ESTOP_SW flag |
| * | HW E-stop pressed | ESTOP_HW flag not yet set | FAULT | E-stop with the ESTOP_HW flag |
| ENABLED | driver `write` fails | — | FAULT | E-stop with the DRIVER flag |
| FAULT | ENABLE(1) | — | FAULT | ACK STATE |
| FAULT | ENABLE(0) | — | FAULT | Disable actuators (already disabled); ACK OK |
| * | CLEAR_FAULT | E-stop not pressed | DISABLED (if in FAULT) | Clear every flag |
| * | CLEAR_FAULT | E-stop pressed | unchanged | ACK STATE |
| DISABLED, FAULT | SET_JOINT_CALIB | valid entries | unchanged | Replace direction/offset of the listed joints |
| ENABLED | SET_JOINT_CALIB | changes a value | ENABLED | Nothing applied; ACK STATE (a new offset would move the actuator output at once) |
| ENABLED | SET_JOINT_CALIB | every value unchanged | ENABLED | ACK OK (lets a host re-apply its calibration after reconnecting) |

An **E-stop** consists of these steps: set the flag; if ENABLED, perform a soft stop; call `enable(false)` on every actuator; switch to FAULT; send STATUS immediately.

JOINT_TARGETS and PROFILE_CMD are only valid in ENABLED (REQ-STM-002).

## 3. Setpoint initialisation on ENABLE (REQ-STM-004)

| Joint | Actuator | Setpoint = Target = |
|---|---|---|
| POSITION | open loop (`read == NULL`) | `home` |
| POSITION | with feedback | `clamp(measured position, min_pos, max_pos)` |
| VELOCITY / EFFORT | any | 0 |

Rationale: an RC servo does not report its real position, so it is brought to a known pose; an actuator with an encoder starts from where it is to avoid a jump.

## 4. Command watchdog (REQ-SAF-001..003)

- Only active when `cmd_timeout_ms > 0` and the robot is ENABLED.
- Triggers when `now − last_cmd > cmd_timeout_ms` (strictly greater), checked every control cycle. The maximum detection delay is 1 cycle.
- `last_cmd` is refreshed by: PING, successful ENABLE(1), successful JOINT_TARGETS, successful PROFILE_CMD.

| Policy | Behaviour | Recovery | Suits |
|---|---|---|---|
| `RC_TIMEOUT_HOLD` | Profile `on_stop`; POSITION joints keep `target = setpoint` as is; VELOCITY/EFFORT joints go to 0; stays ENABLED, CMD_TIMEOUT flag | Automatic on a command that refreshes the watchdog | Legged robots, arms (going limp would make them collapse) |
| `RC_TIMEOUT_DISABLE` | E-stop with the CMD_TIMEOUT flag | CLEAR_FAULT + ENABLE | Fast vehicles, high-force robots |

## 5. Emergency stop

| Source | Detection | Maximum delay | Flag |
|---|---|---|---|
| Physical button (`estop_pin`, `estop_active_low`) | Read every control cycle, and on ENABLE | 1 control cycle | ESTOP_HW |
| ESTOP command | When the command is handled | command handling time | ESTOP_SW |
| Driver write error | Within the control cycle | 1 cycle | DRIVER |

- Releasing the physical button does not recover automatically. CLEAR_FAULT is rejected while the button is pressed (REQ-SAF-005).
- STATUS is sent immediately on an E-stop, without waiting for telemetry (REQ-SAF-004).

## 6. Failure scenario analysis (abridged)

| # | Scenario | Detection | Reaction | Requirement | Test |
|---|---|---|---|---|---|
| F1 | Host hangs, cable lost | Watchdog | HOLD or FAULT | SAF-001..003 | TC-SAF-001..003, TC-SYS-005 |
| F2 | Line noise | CRC/COBS | Drop the frame, count `rx_bad` | PRO-001, PRO-002, PRO-008 | TC-PRO-005, TC-COM-004 |
| F3 | Oversized frames / continuous garbage | `rx_buf` overflow | Drop until the next 0x00 | PRO-008 | TC-COM-005 |
| F4 | Host sends a dangerous target (out of bounds, NaN, large jump) | Command validation | Reject, or clamp + rate limit | CTL-002, CTL-005 | TC-CTL-001, 002, 004 |
| F5 | Partially invalid multi-joint command | Validation before applying | Reject entirely | SAF-008 | TC-CTL-004, TC-PRF-003 |
| F6 | Someone presses the stop button | GPIO every cycle | FAULT ≤ 1 cycle | SAF-005, 006 | TC-SAF-005, 006, TC-HIL-004 |
| F7 | Driver/bus failure (I2C hang...) | `write` returns an error | FAULT DRIVER | SAF-007 | TC-SAF-007 |
| F8 | Power-up with the robot in an unusual pose | — | DISABLED, wait for ENABLE | CFG-005 | TC-CFG-001 |
| F9 | ENABLE after the shaft was turned by hand | Encoder read even while disabled | Start from the measured position | STM-004, CTL-008 | TC-STM-005 |
| F10 | Loop delayed (debugger, long interrupt) | Real `dt` | `dt` clamped ≤ 0.1 s, no catch-up burst | CTL-001 | TC-CTL-007 |

## 7. Limitations

- robot_core is **not** a certified safety function. For robots that can cause injury, the emergency stop button MUST cut motor power in hardware (relay, contactor, MOSFET), independently of the firmware.
- Open-loop RC servos: on ENABLE, the servo jumps to `home` at the servo's maximum speed; the core cannot limit this jump.
- The MCU's hardware watchdog (IWDG) is not part of robot_core; the application SHOULD enable it and refresh it in the control task.
- The bare-metal lock is a no-op: calling `rc_core_*` from an ISR is unsupported.

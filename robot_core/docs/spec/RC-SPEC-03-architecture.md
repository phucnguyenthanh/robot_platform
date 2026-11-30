# RC-SPEC-03 — Architecture

| Document ID | RC-SPEC-03 | Version | 1.0 | Applies to | robot_core 1.1.0 |
|---|---|---|---|---|---|

## 1. Layers

```
┌───────────────────────────────────────────────────────────────────────┐
│ Application: main()  ·  robot configuration (rc_robot_desc_t)         │
├───────────────────────────────────────────────────────────────────────┤
│ rc_core  (src/rc_core.c)                                              │
│   state machine · control loop · command handling · telemetry         │
├──────────────────────┬──────────────────────┬─────────────────────────┤
│ rc_protocol          │ profiles/            │ drivers/                │
│ CRC, COBS, framing,  │ joint_direct         │ servo_pwm               │
│ writer/reader        │ diff_drive           │ dc_motor (+ openloop)   │
│                      │ legged (IK)          │ sensors_basic           │
├──────────────────────┴──────────────────────┴─────────────────────────┤
│ rc_osal.h (5 functions)              │ rc_hal.h (table of 8 fn ptrs)  │
├──────────────────────────────────────┼────────────────────────────────┤
│ ports/posix · freertos · cortexm     │ ports/posix (sim) · stm32      │
└──────────────────────────────────────┴────────────────────────────────┘
```

Dependency rules (REQ-GEN-003):

| Module | May depend on |
|---|---|
| `src/`, `drivers/`, `profiles/` | `include/rc/*`, the C standard library (`string.h`, `math.h`) |
| `ports/*` | `include/rc/*`, the vendor's RTOS / SDK |
| Application | Everything |

## 2. Modules and responsibilities

| Module | File | Responsibility |
|---|---|---|
| Common types | `rc_types.h`, `rc_config.h` | Error codes, modes, joint state, compile-time limits |
| Core | `rc_core.h/.c` | Initialisation and configuration validation, state machine, control loop, safety supervision, command handling, telemetry |
| Robot description | `rc_robot.h` | Descriptor and runtime state data types; API for profiles |
| Devices | `rc_device.h` | Actuator and sensor interfaces |
| Protocol | `rc_protocol.h/.c` | CRC16, COBS, framing/deframing, binary writer/reader |
| HAL | `rc_hal.h/.c` | Hardware function table, registration and access |
| OSAL | `rc_osal.h` | Time, sleep, locking |
| Drivers | `drivers/*.c`, `rc_drivers.h` | Concrete actuator/sensor implementations |
| Profiles | `profiles/*.c`, `rc_profiles.h` | High-level commands, kinematics |

## 3. Data flow

### 3.1 Commands (host → actuator)

```
UART bytes ─► HAL.comm_read ─► rc_core_poll_comm: split frames at 0x00
           ─► rc_frame_decode (COBS + CRC, decoded in place in rx_buf)
           ─► handle: check state and length, read the body
                ├─ JOINT_TARGETS ─► validate everything ─► rc_robot_set_joint_target × n
                └─ PROFILE_CMD   ─► profile.on_command ─► rc_robot_set_joint_target × n
           ─► ACK
```

### 3.2 Control cycle

Order within `rc_core_control_tick(dt)` (`dt` is clamped to (0, 0.1] s; if ≤ 0, `1/control_hz` is used):

1. Read the E-stop button. If pressed and the ESTOP_HW flag is not yet set, call `estop(ESTOP_HW)`.
2. Command watchdog (RC-SPEC-07 §4).
3. If ENABLED: `profile.update(dt)`.
4. For each joint:
   1. If ENABLED: update the setpoint (§4.2), transform to the actuator frame (§4.3), call `actuator.write`. On a write error, call `estop(DRIVER)`.
   2. Call `actuator.update(dt)` if the driver has it (even while disabled).
   3. Update the joint state: use `actuator.read` if available, otherwise estimate it (§4.3).
5. Telemetry if due.

## 4. Timing model

### 4.1 Two ways to run

| Mode | How to call | Notes |
|---|---|---|
| Bare-metal | `for(;;) rc_core_spin_once(&r);` | `spin_once` = poll_comm, then run a tick when `now ≥ next_tick`. The next deadline is `next_tick += period`. If more than 1 period late, reset to `next_tick = now + period` (no catch-up burst) |
| RTOS | A high-priority task runs `rc_core_control_loop`, a low-priority task runs `rc_core_comm_loop` | The control loop uses `rc_osal_sleep_until`; the comm loop polls and then sleeps 1 ms |

The `dt` passed to the tick is the real time measured between two consecutive ticks.

### 4.2 Setpoint update

| Mode | Target clamping on command | Setpoint each cycle |
|---|---|---|
| POSITION | `target ∈ [min_pos, max_pos]` | `sp ← clamp(sp + clamp(target − sp, ±max_vel·dt), min_pos, max_pos)` |
| VELOCITY | `target ∈ [−max_vel, max_vel]` | `sp ← clamp(target, ±max_vel)` |
| EFFORT | `target ∈ [−1, 1]` | `sp ← clamp(target, ±1)` |

On a mode change, the setpoint is initialised to `clamp(state.position, min_pos, max_pos)` for POSITION, or 0 for VELOCITY/EFFORT (REQ-CTL-006).

### 4.3 Joint ↔ actuator transform

`dir` and `offset` are the joint's calibration in use (`rc_joint_rt_t.direction/offset`): initialised from the descriptor (`dir = (direction < 0) ? −1 : +1`), replaceable by the host with SET_JOINT_CALIB (RC-SPEC-08 §2.3):

| Direction | Position | Velocity / effort |
|---|---|---|
| Out to the actuator | `a = dir · sp + offset` | `a = dir · sp` |
| Read back to the joint | `q = dir · (a − offset)` | `q̇ = dir · ȧ` |

Open-loop actuators (`read == NULL`):
- POSITION joint: `state.position = sp`, `state.velocity = (sp − sp_prev) / dt`.
- VELOCITY joint: `state.velocity = sp` when ENABLED, 0 when disabled.

## 5. Threads and locking

| Context | Calls | Notes |
|---|---|---|
| Control task | `rc_core_control_tick` | Holds the lock for the whole tick |
| Communication task | `rc_core_poll_comm` → `rc_core_handle_payload` | Only holds the lock while handling a payload. Reading bytes and splitting frames needs no lock |
| Other public APIs | `rc_core_enable/estop/clear_faults` | Take the lock themselves |
| Profile callbacks | `init/on_command/update/on_stop` | Run while the core **holds the lock**. May only call `rc_robot_*`, NEVER `rc_core_*` |

- The lock does not need to support recursion: the core never locks twice.
- Every message is sent while holding the lock, so the two buffers `tx_payload` and `tx_frame` can be shared between the two tasks.
- Bare-metal: the lock is a no-op because everything runs sequentially in the main loop and ISRs never touch robot state. Do not disable interrupts in the lock, because a tick can take a few ms (I2C writes).
- FreeRTOS: the lock is a mutex with priority inheritance.

## 6. Memory

- No dynamic allocation (REQ-GEN-002). The application provides `rc_robot_t` (a static variable) and the drivers' `priv` structs.
- `rc_robot_t` contains: runtime state for `RC_MAX_JOINTS` joints, an `RC_MAX_FRAME` receive buffer, and `RC_MAX_PAYLOAD + RC_MAX_FRAME` transmit buffers. Its measured size is 1896 bytes with the default configuration (REQ-NFR-001 ≤ 2048), including 8 bytes of calibration per joint.
- Stack: `poll_comm` uses about 64 bytes (`RC_COMM_CHUNK`) plus locals. `JOINT_TARGETS` uses about 6 bytes × `RC_MAX_JOINTS`. ≥ 2 KB per task is recommended on FreeRTOS.
- Configuration (`rc_robot_desc_t`, `*_cfg_t`) SHOULD be declared `const` so it lives in flash.

## 7. Extension points

| To add | Do this | No changes needed in |
|---|---|---|
| A new robot | One `rc_robot_desc_t` configuration file | Core, drivers, profiles |
| New hardware | One driver: an `rc_actuator_ops_t` or `rc_sensor_ops_t` table | Core, profiles |
| A new robot type | One `rc_profile_t` profile | Core, drivers |
| A new RTOS | 5 OSAL functions | Everything else |
| A new board | One `rc_hal_t` table | Everything else |

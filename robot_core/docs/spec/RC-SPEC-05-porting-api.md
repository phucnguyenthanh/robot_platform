# RC-SPEC-05 — Public API and port interfaces

| Document ID | RC-SPEC-05 | Version | 1.0 | Applies to | robot_core 1.1.0 |
|---|---|---|---|---|---|

## 1. General conventions

- Every header lives in `include/rc/`, has an include guard and is wrapped in `extern "C"` (REQ-GEN-004).
- Functions that can fail return `rc_err_t`: `RC_OK = 0`, error codes are negative (see RC-SPEC-04 §5; additionally `RC_ERR_CRC = −5`, `RC_ERR_FRAME = −6`, `RC_ERR_NOMEM = −8` are used internally).
- NULL pointers passed to the public API return `RC_ERR_PARAM`, or are safely ignored by `void` functions.

## 2. Core API (`rc_core.h`)

| Function | Lock | Description | Returns |
|---|---|---|---|
| `rc_core_init(r, desc)` | no | Validates the configuration (RC-SPEC-08), initialises actuators/sensors/profile, puts the robot in DISABLED. When the configuration is valid, `*r` is cleared before initialisation | `OK`, `PARAM`, `UNSUPPORTED`, `HW` |
| `rc_core_poll_comm(r)` | while handling a payload | Reads the HAL, splits frames, handles commands. Non-blocking | — |
| `rc_core_control_tick(r, dt)` | yes | One control cycle (RC-SPEC-03 §3.2) | — |
| `rc_core_spin_once(r)` | yes | Bare-metal: poll, then run a tick if due | — |
| `rc_core_control_loop(r)` | yes | Infinite loop for the control task | does not return |
| `rc_core_comm_loop(r)` | yes | Infinite loop for the communication task | does not return |
| `rc_core_enable(r, on)` | yes | Turn power on/off | `OK`, `STATE`, `HW` |
| `rc_core_estop(r, fault)` | yes | Emergency stop, sets the `fault` flag | — |
| `rc_core_clear_faults(r)` | yes | Clear faults, return to DISABLED | `OK`, `STATE` |
| `rc_core_handle_payload(r, p, n)` | yes | Handle one decoded payload (public for testing) | — |

API for profiles (`rc_robot.h`). Called **while holding the lock**, i.e. from inside a callback:

| Function | Description |
|---|---|
| `rc_robot_set_joint_target(r, j, mode, v)` | Validates (index, mode, NaN, driver-supported mode), clamps per mode, changes mode safely |
| `rc_robot_joint_in_limits(r, j, pos)` | `true` if `pos` is finite and within `[min_pos, max_pos]` |

## 3. OSAL (`rc_osal.h`)

| Function | Contract |
|---|---|
| `uint64_t rc_osal_time_us(void)` | Monotonic time in µs, does not overflow within any realistic run time. Callable from any task |
| `void rc_osal_sleep_ms(uint32_t)` | Yield the CPU for at least `ms` milliseconds (bare-metal may busy-wait) |
| `void rc_osal_sleep_until(uint64_t *next, uint32_t period)` | Sleep until `*next + period`, then `*next += period`. Returns immediately if the deadline has passed |
| `void rc_osal_lock(void)` / `rc_osal_unlock(void)` | Mutual exclusion between the control task and the communication task. Recursive locking is not required |

Available ports:

| Port | Time | Lock | Notes |
|---|---|---|---|
| `ports/posix` | `clock_gettime(CLOCK_MONOTONIC)`, or a fake clock for tests | `pthread_mutex` | `rc_posix_use_fake_clock`, `rc_posix_advance_us` |
| `ports/freertos` | Tick extended to 64 bits (1-tick resolution), or the µs hook `RC_FREERTOS_TIME_US_HOOK` | Mutex (priority inheritance) | `rc_osal_freertos_init`, `rc_freertos_start(robot, prio_ctrl, prio_comm)`. The control period should be a multiple of the tick |
| `ports/cortexm_baremetal` | DWT CYCCNT extended to 64 bits | no-op (RC-SPEC-03 §5) | `rc_osal_cortexm_init`. `time_us` must be called at least once every 2³² CPU cycles |

## 4. HAL (`rc_hal.h`)

`rc_hal_register(const rc_hal_t *)` is called once before `rc_core_init`. Functions the board lacks are left NULL.

| Field | Contract | Used by |
|---|---|---|
| `pwm_set_pulse_us(ch, us)` | Set a servo-style pulse width (~20 ms period); 0 = no pulses | servo_pwm |
| `pwm_set_duty(ch, duty)` | Duty ∈ [0, 1] | dc_motor |
| `gpio_write(pin, level)` / `gpio_read(pin)` | Digital GPIO. `pin` is a logical number mapped by the board | dc_motor, sensor_gpio, E-stop |
| `encoder_read(ch)` | Signed accumulated counter, may wrap past 32 bits | dc_motor |
| `adc_read(ch)` | Normalised value [0, 1] | sensor_adc |
| `comm_write(data, len)` | Send to the host, should not block. Returns the number of bytes accepted. Should send the whole frame or nothing | core |
| `comm_read(buf, max)` | NON-blocking. Returns 0 if no data is available | core |

## 5. Driver interface (`rc_device.h`)

### 5.1 Actuator

```c
struct rc_actuator { const rc_actuator_ops_t *ops; const void *cfg; void *priv; };
```

| `rc_actuator_ops_t` field | Required | Contract |
|---|---|---|
| `modes` | yes | Bitmask `RC_MODE_BIT(m)` of supported modes, non-zero. The core uses it to reject unsupported modes before writing |
| `init(a)` | yes | Validate `cfg`, check the required HAL functions (`RC_ERR_HW` if missing), put the output in a safe state |
| `enable(a, on)` | yes | `on = false`: cut power immediately. `on = true`: allow output on the next `write` |
| `write(a, mode, value)` | yes | Value in the actuator frame (direction/offset already applied). Returns non-`RC_OK` on a hardware error (the core will enter FAULT DRIVER) |
| `update(a, dt)` | no | Called every cycle, **even while disabled** (REQ-CTL-008). MUST NOT output power while disabled |
| `read(a, out)` | no | Measured state in the actuator frame. NULL means open loop |

### 5.2 Sensors

| `rc_sensor_ops_t` field | Required | Contract |
|---|---|---|
| `init(s)` | no | Validate the configuration and HAL |
| `read(s, out, max)` | yes | Write at most `max` values, return the number written. The core calls it with `max = RC_MAX_SENSOR_VALUES` |

## 6. STM32 port (`ports/stm32`)

- The application declares an `rc_stm32_board_t`: a mapping table from logical channels → timer/PCA9685/GPIO/encoder/ADC, plus the UART and I2C. It then calls `rc_stm32_hal_init(&board)` after the `MX_*_Init()` functions. This function also calls `rc_hal_register`.
- Timer PWM for servos: the timer counts at 1 MHz, ARR = 19999, so CCR = µs. PWM for DC motors: duty = CCR/(ARR+1).
- PCA9685: prescale 121 (≈50 Hz), nominal period 19988 µs. Only writes over I2C when a pulse value changes (cached).
- 16-bit encoders: the signed difference is accumulated. They must be read often enough not to wrap more than 32767 counts between two reads.
- UART RX: per-byte interrupt into a 512-byte ring buffer; bytes are dropped when it is full. TX: 1024-byte ring buffer, sent via DMA if `hdmatx` is set, otherwise via IT; a frame that does not fit is dropped entirely.
- The callbacks `HAL_UART_RxCpltCallback/TxCpltCallback/ErrorCallback` are defined by the port. If the project already has them, define `RC_STM32_NO_HAL_CALLBACKS` and call `rc_stm32_on_uart_*` from your own callbacks.
- Written for the STM32F4 (`ADC_SAMPLETIME_84CYCLES`); other chip families may need the constant names adjusted.

## 7. Simulation port (`ports/posix`)

- `rc_sim_hal`: records PWM/duty/GPIO into the `sim_*` arrays; the communication port is two RAM buffers (`sim_rx_push`, `sim_tx_take`).
- `sim_motor_link(enc, pwm, dir, cps)` and `sim_step(dt)`: ideal motor model, `encoder += ±duty · cps · dt`.
- `examples/sim_main.c` (`build/rc_sim hexapod|diffdrive`): a virtual MCU attached to a pty so a real host can connect to it (REQ-PRT-004).

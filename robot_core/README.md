# robot_core: shared firmware layer for the MCU

C11 firmware shared by every robot you design. The only robot-specific part is **one configuration file**: how many joints the robot has, which motor drives each joint, which sensors it has, and what kind of robot it is. The core, drivers, protocol and safety mechanisms are shared by all of them.

```
            Host (PC / Raspberry Pi / ROS 2)
                    │  UART/USB, COBS + CRC16 frames
┌───────────────────▼──────────────────────────────────┐
│ rc_core   safety state machine · control loop        │
│           position/rate limits · telemetry · commands│
├──────────────┬───────────────────┬───────────────────┤
│ profiles/    │ drivers/          │ robot config      │
│ joint_direct │ servo_pwm         │ (examples/...)    │
│ diff_drive   │ dc_motor (+PID)   │ hexapod_config.c  │
│ legged (IK)  │ sensor adc/gpio   │ diffdrive_config.c│
├──────────────┴───────────────────┴───────────────────┤
│ rc_osal.h (5 functions)    │ rc_hal.h (8 functions)   │
├────────────────────────────┼─────────────────────────┤
│ ports/freertos             │ ports/stm32 (Cube HAL,   │
│ ports/cortexm_baremetal    │   PCA9685, UART DMA)     │
│ ports/posix (PC, tests)    │ ports/posix (simulation) │
│ <your RTOS kernel>         │ <your board>             │
└────────────────────────────┴─────────────────────────┘
```

## Directory layout

| Directory | Contents |
|---|---|
| `include/rc/` | The entire public API |
| `src/` | Core (`rc_core.c`), protocol (`rc_protocol.c`) |
| `drivers/` | RC servo, DC motor + encoder, ADC/GPIO sensors |
| `profiles/` | Robot types: direct joint control, differential drive, legged robot |
| `ports/` | OSAL/HAL for PC, FreeRTOS, Cortex-M bare-metal, STM32 HAL |
| `examples/` | 18-servo hexapod (FreeRTOS), differential drive (bare-metal), virtual MCU on PC |
| `tools/` | Host-side Python library, CLI, tests |
| `tests/` | C tests organised by `TC-*` test case (run on PC), stub headers for the embedded ports |
| `docs/` | Specs, test plan, test cases, reports |

## Documentation and testing

The specs, test plan, test cases and result report live in `docs/` (index in `docs/README.md`):

- `docs/spec/`: 8 specification documents RC-SPEC-01..08 (overview, `REQ-*` requirements, architecture, protocol, API/porting, drivers/profiles, safety, configuration)
- `docs/test/`: plan (RC-TP), `TC-*` test cases traced to requirements (RC-TC), result report (RC-TR), observations (RC-OBS)

```bash
make report     # run every automated test level, regenerate docs/test/RC-TR-test-report.md
```

## Try it now on a PC (no hardware needed)

```bash
make test       # 58 C test cases (ASan/UBSan) + Python tests + end-to-end tests
make sim
./build/rc_sim hexapod              # prints the virtual port, e.g. /dev/pts/5
pip install pyserial
python3 tools/rc_cli.py -p /dev/pts/5 info
python3 tools/rc_cli.py -p /dev/pts/5 enable
python3 tools/rc_cli.py -p /dev/pts/5 foot 0 0.10 0.0 -0.08
python3 tools/rc_cli.py -p /dev/pts/5 watch
```

`./build/rc_sim diffdrive` runs a virtual differential-drive robot with simulated motors and encoders.

## Deploying to STM32 (STM32CubeIDE)

1. Create a CubeMX project following the notes at the top of `examples/hexapod/main_freertos.c` (or `examples/diffdrive/main_baremetal.c`).
2. Add to the project: `include/`, `src/`, `drivers/`, `profiles/`, **one** OSAL port (`ports/freertos` or `ports/cortexm_baremetal`), `ports/stm32`, and the robot configuration file.
3. Add include paths: `include`, `ports/stm32`, `ports/freertos` (or `ports/cortexm_baremetal`).
4. Enable the FPU (`-mfpu=fpv4-sp-d16 -mfloat-abi=hard`) and link libm (`-lm`).
5. In `main()`, after the `MX_xxx_Init()` calls: call `app_start()` (FreeRTOS) or `app_main()` (bare-metal).

The embedded ports (`ports/freertos`, `ports/cortexm_baremetal`, `ports/stm32`) have been test-compiled with `-Werror` against stub headers (`make check-ports`), **but have not run on a real board**. When flashing for the first time, bring things up one at a time: UART PING, then one servo, then the whole robot.

Memory: `rc_robot_t` takes about 1.6 KB of RAM (with `RC_MAX_JOINTS=32`). Core + drivers + profiles is about 10–15 KB of flash; this figure is estimated from an x86 `-Os` build and has not been measured on ARM.

## New robot = write one configuration file

```c
static const rc_servo_pwm_cfg_t s_cfg[3] = { /* channel, min/max pulse, min/max angle */ };
static rc_servo_pwm_priv_t     s_priv[3];
static rc_actuator_t actuators[3] = {
    { &rc_servo_pwm_ops, &s_cfg[0], &s_priv[0] }, ...
};
static const rc_joint_desc_t joints[3] = {
    { .name = "base", .actuator = 0, .mode = RC_MODE_POSITION, .direction = 1,
      .offset = 0.0f, .min_pos = -1.5f, .max_pos = 1.5f, .max_vel = 2.0f, .home = 0.0f },
    ...
};
const rc_robot_desc_t my_arm_desc = {
    .name = "arm3", .control_hz = 50, .telemetry_hz = 20,
    .cmd_timeout_ms = 500, .timeout_policy = RC_TIMEOUT_HOLD,
    .actuators = actuators, .num_actuators = 3,
    .joints = joints, .num_joints = 3,
    .profile = &rc_profile_joint_direct,
    .estop_pin = -1,
};
```

`rc_core_init()` validates the configuration and rejects common mistakes: a joint pointing to a non-existent actuator, two joints sharing one actuator, `home` outside the limits, a mode the driver does not support.

Per-joint transform convention: `actuator_value = direction × joint_value + offset`. Use `direction = -1` for mirror-mounted servos (left/right legs), and `offset` to calibrate the zero position.

The `direction`/`offset` written here are only the **defaults**. The host can replace them at run time without reflashing (SET_JOINT_CALIB, RC-SPEC-08 §2.3), and the Pi keeps them in a YAML file (`rc_ctl calib save/load`, see the root README). Changes are refused while the robot is ENABLED, and a reset returns to the values in this file.

## New hardware type = write a driver

Implement `rc_actuator_ops_t` (see `include/rc/rc_device.h`): `init`, `enable`, `write`, plus `update`/`read` if there is feedback. Declare the supported modes in the `modes` field. Good candidates to add next: bus servos (Dynamixel, Feetech STS), BLDC over CAN, steppers, I2C IMUs (use `rc_sensor_ops_t`).

## New robot type = write a profile

Implement `rc_profile_t`:

- `on_command` receives a high-level command and calls `rc_robot_set_joint_target()`.
- `update(dt)` runs every cycle; use it to generate trajectories or gaits.
- `on_stop` performs a safe stop.

All callbacks run while the core holds its lock, so they must not call `rc_core_*()`.

## Porting to another RTOS (Zephyr, your own kernel...)

Just implement the 5 functions in `include/rc/rc_osal.h`: `rc_osal_time_us`, `rc_osal_sleep_ms`, `rc_osal_sleep_until`, `rc_osal_lock`, `rc_osal_unlock`. Then create two tasks: `rc_core_control_loop()` at high priority and `rc_core_comm_loop()` at a lower priority. The core calls no other RTOS API.

## Safety

| Situation | Behaviour |
|---|---|
| Startup | `DISABLED`: servos get no pulses, motors at duty 0 |
| `ENABLE` | Position joints start from `home` (open-loop servos) or from the measured position (with encoders) |
| Position command | Clamped to `[min_pos, max_pos]`, moves no faster than `max_vel` |
| Velocity command | Clamped to `±max_vel`; differential drive scales both wheels by the same ratio to keep the turn radius |
| Host silent longer than `cmd_timeout_ms` | `HOLD`: hold position, velocity to 0, clears itself on a new command. `DISABLE`: cut power, enter `FAULT` |
| Physical E-stop / `ESTOP` command / driver error | Cut power immediately, enter `FAULT`. Must send `CLEAR_FAULT` (and release the button), then `ENABLE` again |
| Multi-joint/multi-leg command | Everything is validated first and applied only if all of it is valid |

Software cannot replace a hardware E-stop. For robots with significant force, the emergency stop button should cut motor power with a relay or MOSFET.

## Protocol

Fully described at the top of `include/rc/rc_protocol.h`. Each frame is `COBS(payload + CRC16) + 0x00`, the payload is `[type][seq][body]`, numbers are little-endian. High-level commands per profile:

- `diff_drive`, cmd 1 `TWIST`: `v` (m/s), `w` (rad/s)
- `legged`, cmd 1 `FOOT_TARGETS`: `n` tuples of (leg, x, y, z) in metres, in each leg's own frame

`tools/rc_proto.py` is a Python implementation of the protocol. Tests compare it byte for byte with frames produced by the C firmware.

## Hexapod notes

- RC servos only accept pulses at 50 Hz, so `control_hz = 50`. The PCA9685 is only written over I2C when a pulse value changes, so it does not eat into the control loop's time.
- Re-measure `COXA_LEN/FEMUR_LEN/TIBIA_LEN` for your print, then adjust each joint's `offset`: send angle 0 and check that the servo sits at the model's zero position. Use `rc_ctl calib set` for this; there is no need to reflash for every try.
- The PCA9685's internal oscillator is off by about ±10%. If all servos are consistently off, adjust `PCA_PRESCALE_50HZ`/`PCA_PERIOD_US` in `ports/stm32/hal_stm32.c`.

## Suggested next steps

1. Add a gait generator (tripod/wave gait) to `profile_legged`'s `update()`, taking a body velocity command.
2. Write a ROS 2 bridge node using `rc_proto.RobotLink`: publish `/joint_states`, subscribe to `/cmd_vel`.
3. Write an OSAL port for Zephyr, or for your own RTOS kernel.

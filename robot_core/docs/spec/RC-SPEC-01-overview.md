# RC-SPEC-01 — Overview

| Document ID | RC-SPEC-01 | Version | 1.0 | Applies to | robot_core 1.1.0 |
|---|---|---|---|---|---|

## 1. Purpose

This document describes the scope, context and constraints of **robot_core**. It is a shared software layer running on a microcontroller (MCU) that lets the same firmware control many different kinds of robots (legged robots, wheeled vehicles, arms...). The only robot-specific part is configuration data.

## 2. Scope

### 2.1 In scope

| Item | Description |
|---|---|
| Control core | Safety state machine, fixed-period control loop, position/rate limits, command handling, telemetry |
| Protocol | Binary host ↔ MCU protocol over a byte stream (UART/USB CDC), COBS + CRC16 frames |
| Drivers | RC servo (PWM), DC motor + H-bridge with/without encoder, ADC sensor, GPIO sensor |
| Profiles | Direct joint control, differential drive/skid-steer, legged robot with 3 DOF per leg |
| Ports | OSAL: POSIX, FreeRTOS, Cortex-M bare-metal. HAL: PC simulation, STM32Cube HAL (with PCA9685) |
| Host tools | Python library `rc_proto`, CLI `rc_cli`, virtual MCU `rc_sim` |

### 2.2 Out of scope (version 1.0)

- Gait generation for legged robots. The host sends foot coordinates.
- A ROS 2 bridge node. `rc_proto.RobotLink` is the basis for building it.
- Bootloader, remote firmware updates, storing configuration in flash.
- Certified safety functions (SIL/PL). See the limitations in RC-SPEC-07 §6.
- Ports for Zephyr or a custom RTOS kernel. The OSAL interface is ready for them to be added later.

## 3. System context

```
┌──────────────────────────────┐        UART / USB CDC        ┌──────────────────────────────┐
│ Host                         │  COBS + CRC16 frames (RC-04) │ MCU (STM32, ...)             │
│ PC / Raspberry Pi / ROS 2    │ ◄──────────────────────────► │ robot_core + robot config    │
│ rc_proto.RobotLink, rc_cli   │                              │                              │
└──────────────────────────────┘                              └──────┬───────────────────────┘
                                                                     │ PWM, GPIO, encoder, ADC, I2C
                                                              ┌──────▼───────────────────────┐
                                                              │ Servos, DC motors, sensors,  │
                                                              │ emergency stop button        │
                                                              └──────────────────────────────┘
```

Division of responsibilities:

- The **host** does high-level computation (planning, complex kinematics, user interface). The host sends commands periodically and monitors state.
- **robot_core** guarantees the real-time behaviour of the control loop, applies safety limits, and stops the robot on loss of communication or on a fault.

## 4. Terminology

| Term | Definition |
|---|---|
| Actuator | A physical actuating device (servo, motor) controlled through a driver |
| Joint | A logical degree of freedom of the robot. Each joint is bound to exactly one actuator, with a direction, offset and limits |
| Driver | A module implementing the `rc_actuator_ops_t` or `rc_sensor_ops_t` interface for one kind of hardware |
| Profile | A "robot type" plugin. Takes high-level commands and turns them into joint targets |
| Robot descriptor | The `rc_robot_desc_t` structure listing actuators, joints, sensors, profile and safety parameters |
| OSAL | Operating system abstraction layer: time, sleep, locking |
| HAL | Board hardware abstraction layer: PWM, GPIO, encoder, ADC, communication |
| Target | The value set for a joint by the host or the profile |
| Setpoint | The value actually sent to the actuator after clamping and rate limiting |
| Control cycle | One execution of `rc_core_control_tick`, at frequency `control_hz` |
| Command watchdog | Mechanism that detects the host being silent longer than `cmd_timeout_ms` |
| E-stop | Emergency stop, via a physical button (HW) or a command (SW) |
| COBS | Consistent Overhead Byte Stuffing: an encoding that removes 0x00 bytes from the data |
| HIL | Hardware-in-the-loop: testing on real hardware |

## 5. Constraints and assumptions

| ID | Contents |
|---|---|
| C-01 | C11 language, no compiler extensions. Headers usable from C++ |
| C-02 | Target MCU is Cortex-M4F or higher (single-precision FPU). Cortex-M0 still works but does floating point in software |
| C-03 | No dynamic allocation. All memory is static or provided by the application |
| C-04 | Encoders are relative: position 0 is the position at the first sample after startup |
| C-05 | Host and MCU are both little-endian, floats are IEEE-754 binary32 |
| C-06 | An actuator belongs to only one joint. Mechanically coupled joints (differentials...) must be handled in a profile |
| A-01 | The host sends commands or PINGs with a period shorter than `cmd_timeout_ms` |
| A-02 | The HAL `comm_write` does not block for long (DMA/ring buffer recommended) |

## 6. Related documents

- RC-SPEC-02 → RC-SPEC-08: detailed specifications.
- RC-TP, RC-TC, RC-TR: test plan, test cases, test report.
- `README.md` in the root directory: build, integration and adding-a-robot guide.

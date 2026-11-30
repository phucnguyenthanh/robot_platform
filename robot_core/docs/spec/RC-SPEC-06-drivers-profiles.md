# RC-SPEC-06 — Built-in drivers and profiles

| Document ID | RC-SPEC-06 | Version | 1.0 | Applies to | robot_core 1.1.0 |
|---|---|---|---|---|---|

## 1. Overview

| Name | Kind | Mode | Feedback | File |
|---|---|---|---|---|
| `rc_servo_pwm_ops` | actuator | POSITION | none | `drivers/servo_pwm.c` |
| `rc_dc_motor_ops` | actuator | POSITION, VELOCITY, EFFORT | encoder (required) | `drivers/dc_motor.c` |
| `rc_dc_motor_openloop_ops` | actuator | VELOCITY, EFFORT | none | `drivers/dc_motor.c` |
| `rc_sensor_adc_ops` | sensor | 1 value | — | `drivers/sensors_basic.c` |
| `rc_sensor_gpio_ops` | sensor | `count` values of 0/1 | — | `drivers/sensors_basic.c` |
| `rc_profile_joint_direct` | profile | — | — | `profiles/profile_basic.c` |
| `rc_profile_diff_drive` | profile | TWIST | — | `profiles/profile_basic.c` |
| `rc_profile_legged` | profile | FOOT_TARGETS | — | `profiles/profile_legged.c` |

## 2. Drivers

### 2.1 PWM servo (`rc_servo_pwm_cfg_t`)

| Parameter | Meaning |
|---|---|
| `pwm_ch` | Logical PWM channel |
| `min_us`, `max_us` | Pulse width at `min_angle` and `max_angle`; requires `max_us > min_us` |
| `min_angle`, `max_angle` | rad; requires `max_angle > min_angle` |

Behaviour (REQ-DRV-001):
- `init`: validates parameters, requires `pwm_set_pulse_us`, outputs 0 µs.
- `write(POSITION, v)`: `v` is clamped to `[min_angle, max_angle]`, then `us = min_us + (v − min_angle)/(max_angle − min_angle) · (max_us − min_us)`, rounded. Only output while enabled. Other modes return `UNSUPPORTED`.
- `enable(false)`: outputs 0 µs (servo goes limp). `enable(true)` does not emit pulses by itself.
- No `read`: the core estimates the position from the setpoint.

### 2.2 DC motor with encoder (`rc_dc_motor_cfg_t`, `rc_dc_motor_ops`)

| Parameter | Meaning |
|---|---|
| `pwm_ch`, `dir_pin`, `dir_pin2` | Duty channel, direction pins IN1, IN2 (`RC_NO_PIN` if the driver has only 1 direction pin) |
| `enc_ch`, `invert_encoder` | Encoder channel (required with these ops), sign inversion |
| `counts_per_unit` | Counts per 1 rad at the output (gearbox included), > 0 |
| `max_vel` | rad/s at 100% duty, > 0. Used for feed-forward |
| `vel_kp`, `vel_ki` | Velocity PI: error (rad/s) → duty |
| `pos_kp` | Position P: error (rad) → target velocity (rad/s) |
| `vel_filter` | Low-pass filter factor for measured velocity, ∈ (0, 1]; out-of-range values are treated as 1 |

Algorithm on each `update(dt)` (REQ-DRV-002, REQ-DRV-003):

```
cnt   = encoder_read(enc_ch) (sign-inverted if invert)
delta = (int32)((uint32)cnt − (uint32)last)          // correct even on 32-bit wrap-around
pos  += delta / counts_per_unit
vel  += α · (delta/counts_per_unit/dt − vel)
if disabled: stop here (no output)
EFFORT  : duty = target
VELOCITY: vt = target
POSITION: vt = clamp(pos_kp · (target − pos), ±max_vel)
          duty = vt/max_vel + vel_kp·(vt − vel) + I,  I = clamp(I + vel_ki·(vt − vel)·dt, ±1)
output: dir_pin = (duty ≥ 0), dir_pin2 = the opposite, pwm = |clamp(duty, ±1)|
```

- The first encoder sample becomes the zero reference (relative encoder, SPEC-01 C-04).
- A mode change or enable/disable resets the integrator `I`.
- `enable(false)`: duty 0 immediately (REQ-DRV-005).
- `read` returns `(pos, vel, duty)`.

### 2.3 Open-loop DC motor (`rc_dc_motor_openloop_ops`)

Uses the same `rc_dc_motor_cfg_t` but needs no encoder. VELOCITY gives `duty = target/max_vel`; EFFORT gives `duty = target` (REQ-DRV-004). No `read`.

### 2.4 Sensors

| Driver | Configuration | Returned values |
|---|---|---|
| ADC | `ch, scale, offset` | `adc_read(ch) · scale + offset` (1 value). Requires HAL `adc_read` |
| GPIO | `pins[], count, active_low` | `count` values: 1.0 if active, 0.0 otherwise. Honours `max`. Requires HAL `gpio_read` |

## 3. Profiles

### 3.1 `joint_direct`

No callbacks. PROFILE_CMD returns UNSUPPORTED. The host controls the robot with JOINT_TARGETS (REQ-PRF-001). Used for arms or when kinematics are computed on the host/ROS 2.

### 3.2 `diff_drive` (`rc_diff_drive_cfg_t`)

| Parameter | Constraint |
|---|---|
| `left[], n_left`, `right[], n_right` | 1..4 wheels per side; the joints exist and are declared in VELOCITY mode |
| `wheel_radius r`, `track_width b` | > 0 (m) |
| `max_lin_vel`, `max_ang_vel` | > 0 |

Command `cmd = 1 TWIST`, body `v:f32` (m/s), `w:f32` (rad/s), exactly 8 bytes (REQ-PRF-002):

1. NaN/Inf or wrong length returns `PARAM`.
2. Clamp `v ∈ ±max_lin_vel`, `w ∈ ±max_ang_vel`.
3. Compute `ω_L = (v − w·b/2)/r`, `ω_R = (v + w·b/2)/r`.
4. `L = min(max_vel of the wheel joints)`. If `max(|ω_L|, |ω_R|) > L`, multiply both by `L / max(...)` to keep the turn radius.
5. Set the VELOCITY target of every left wheel to `ω_L` and every right wheel to `ω_R`.

`on_stop`: sets every wheel to 0.

### 3.3 `legged` (`rc_legged_cfg_t`)

Each leg (`rc_leg_cfg_t`) has 3 joints `coxa, femur, tibia` (POSITION mode) and 3 lengths `L1 = coxa_len ≥ 0`, `L2 = femur_len > 0`, `L3 = tibia_len > 0`. At most 8 legs.

**Leg frame:** origin at the coxa axis, x outward, y sideways, z up. Each leg uses its own frame, so left and right legs receive the same coordinates for the same pose; mirror symmetry is handled by the joints' `direction/offset`.

**Angle conventions and IK** (REQ-PRF-003):

```
coxa  = atan2(y, x)
ρ     = √(x² + y²) − L1 ;  d = √(ρ² + z²)
requires |L2 − L3| + ε < d < L2 + L3 − ε     (ε = 1e-6), otherwise RANGE
femur = atan2(z, ρ) + acos((L2² + d² − L3²) / (2·L2·d))     // knee points up
tibia = acos((L2² + L3² − d²) / (2·L2·L3)) − π             // 0 = fully extended, negative = folded down
```

FK (used for verification): `ρ = L1 + L2·cos f + L3·cos(f+t)`, `z = L2·sin f + L3·sin(f+t)`, `x = ρ·cos c`, `y = ρ·sin c`.

Command `cmd = 1 FOOT_TARGETS`, body `n:u8` then `n × (leg:u8, x:f32, y:f32, z:f32)`; the length must be exactly `1 + 13n` (REQ-PRF-004):

1. `n = 0`, `n > num_legs`, wrong length, or `leg` out of range returns `PARAM`.
2. Solve IK for each leg. Out of reach gives `RANGE`; an angle outside the joint's `[min_pos, max_pos]` gives `RANGE`.
3. Only when every leg is valid are the targets set for all 3n joints (atomic).

There is no `update` (no gait yet) and no `on_stop`: when stopping, the core holds every joint in place.

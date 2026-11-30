# Setting up a Raspberry Pi 4 as the robot's main computer

Reference system: **Raspberry Pi 4 (4 GB or more)**, **Ubuntu Server 26.04 LTS 64-bit**, **ROS 2 Lyrical Luth**. This is a Tier 1 pair for Lyrical; Ubuntu provides ready-made images for the Pi 4.

## 1. Preparation

- Write Ubuntu Server 26.04 (64-bit) to an SD card or USB SSD with Raspberry Pi Imager. A USB 3 SSD gives better build speed and durability than an SD card.
- A genuine 5 V 3 A power supply, and a heatsink with a fan. When the CPU throttles, the control period will fluctuate.
- Power the servos/motors **separately**, not from the Pi. Connect a common GND between the Pi, the Nucleo and the motor supply.

## 2. Install ROS 2

```bash
sudo ./scripts/install_ros2.sh        # ros-base, ros2_control, ros2_controllers, xacro, dev tools
rosdep update
echo "source /opt/ros/lyrical/setup.bash" >> ~/.bashrc
```

## 3. System configuration

```bash
sudo ./scripts/setup_pi.sh --service                    # Nucleo over USB (default)
sudo ./scripts/setup_pi.sh --gpio-uart --service        # or over the GPIO UART
sudo ./scripts/setup_pi.sh --isolate-cpu 3 --service    # additionally: reserve core 3 for realtime
sudo reboot
```

The script does the following, and backs up every system file before editing it (`*.bak-robot`):

| Task | Details |
|---|---|
| Permissions | Adds the user to the `dialout` (serial port) and `realtime` (SCHED_FIFO, mlock: `config/99-robot-realtime.conf`) groups |
| Stable device name | `udev/99-robot-mcu.rules` creates `/dev/robot_mcu` for ST-LINK V2-1/V3 and STM32 USB CDC |
| GPIO UART (`--gpio-uart`) | `enable_uart=1`, `dtoverlay=disable-bt` (PL011 → `/dev/ttyAMA0`), removes the serial console from `cmdline.txt`, switches the udev rule to `ttyAMA0` |
| CPU isolation (`--isolate-cpu N`) | `isolcpus=N nohz_full=N rcu_nocbs=N`. Then set the `cpu: N` parameter for the bridge/hardware |
| CPU governor | `cpu-performance.service`: fixes the frequency to reduce jitter |
| Service (`--service`) | `robot-bringup@USER.service` + `/etc/default/robot-bringup` (not enabled) |

### GPIO UART wiring (if not using USB)

| Pi 4 | Nucleo (e.g. USART1) |
|---|---|
| Pin 8 (GPIO14, TX) | PA10 (RX) |
| Pin 10 (GPIO15, RX) | PA9 (TX) |
| Pin 6 (GND) | GND |

Both sides use 3.3 V levels, so they can be connected directly. In CubeMX, change `huart` in `rc_stm32_board_t` to USART1.

### Real-time kernel (optional)

For a 50–200 Hz control loop, the regular kernel combined with an isolated CPU and the performance governor is usually enough. For lower jitter, use Real-time Ubuntu: since 26.04 the realtime kernel is free and has a Raspberry Pi variant. Read the official guide before installing, and do **not** install the generic build on the Pi: https://documentation.ubuntu.com/real-time/. Run `check_system.sh` to see whether the current kernel is PREEMPT_RT.

## 4. Build

```bash
./scripts/build_ws.sh            # creates ~/ros2_ws/src/robot_platform (symlink), rosdep, colcon build
source ~/ros2_ws/install/setup.bash
```

Building on a Pi 4 takes a few minutes. The script limits parallel jobs to 2 so it does not run out of RAM.

## 5. Check

```bash
./scripts/check_system.sh        # model, OS, RT, permissions, governor, throttling, ROS, /dev/robot_mcu, MCU ping
rc_ctl info
rc_ctl bench 60 50               # send commands at 50 Hz for 60 s: error count, bad frames, telemetry latency
```

## 6. Start automatically at boot

```bash
sudo nano /etc/default/robot-bringup          # choose bridge.launch.py or control.launch.py
sudo systemctl enable --now robot-bringup@$USER
journalctl -u robot-bringup@$USER -f
```

## Troubleshooting

| Symptom | Check |
|---|---|
| No `/dev/robot_mcu` | `ls -l /dev/ttyACM*`; `udevadm info -a -n /dev/ttyACM0 \| grep idProduct`, then add the PID to the udev rule |
| `Permission denied` | Did you log out and back in after joining the `dialout` group (`id`)? |
| `TIMEOUT` when connecting | Does the baud rate match between Pi and firmware; is the firmware running; is another process holding the port (`fuser /dev/robot_mcu`)? |
| `PROTOCOL_MISMATCH` | Firmware and rc_host use different protocol versions: flash firmware from the same release |
| Flaky telemetry / `host_frames_bad` increasing | USB/UART cabling, motor noise, common GND; try a lower baud rate |
| `get_throttled` ≠ 0x0 | Weak power supply or overheating: replace the supply, add a fan |

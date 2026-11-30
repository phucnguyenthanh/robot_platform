#!/usr/bin/env bash
# Configures a Raspberry Pi 4 (Ubuntu 26.04) as the robot's main computer.
#
#   sudo ./setup_pi.sh [--user NAME] [--gpio-uart] [--isolate-cpu N] [--no-governor] [--service]
#
#   --user NAME       user that runs the robot (default: the user invoking sudo)
#   --gpio-uart       enable the GPIO UART (pins 8/10, /dev/ttyAMA0), disable Bluetooth and the serial console
#   --isolate-cpu N   reserve CPU core N (e.g. 3) for real-time threads: isolcpus/nohz_full/rcu_nocbs
#   --no-governor     do not pin the CPU governor to performance
#   --service         install the systemd service robot-bringup@USER (not enabled)
#
# Every system file that is modified is first backed up as *.bak-robot.
# Safe to run repeatedly (only adds what is missing).
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
USER_NAME="${SUDO_USER:-}"
GPIO_UART=0
ISOLATE_CPU=""
GOVERNOR=1
SERVICE=0

while [[ $# -gt 0 ]]; do
  case "$1" in
    --user) USER_NAME="$2"; shift 2 ;;
    --gpio-uart) GPIO_UART=1; shift ;;
    --isolate-cpu) ISOLATE_CPU="$2"; shift 2 ;;
    --no-governor) GOVERNOR=0; shift ;;
    --service) SERVICE=1; shift ;;
    -h|--help) sed -n '2,15p' "$0"; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; exit 2 ;;
  esac
done
if [[ $EUID -ne 0 ]]; then echo "Run with sudo." >&2; exit 1; fi
if [[ -z "$USER_NAME" ]] || ! id "$USER_NAME" >/dev/null 2>&1; then
  echo "Cannot determine the user (use --user NAME)." >&2; exit 1
fi
if [[ -n "$ISOLATE_CPU" && ! "$ISOLATE_CPU" =~ ^[0-3]$ ]]; then
  echo "--isolate-cpu must be 0..3 on a Pi 4" >&2; exit 2
fi

BOOT=/boot/firmware
[[ -d "$BOOT" ]] || BOOT=/boot
backup() { [[ -f "$1" && ! -f "$1.bak-robot" ]] && cp "$1" "$1.bak-robot" || true; }
add_line() { grep -qxF "$2" "$1" 2>/dev/null || echo "$2" >> "$1"; }
REBOOT=0

echo "== Groups and permissions for $USER_NAME"
groupadd -f realtime
usermod -aG dialout,realtime "$USER_NAME"
install -m 0644 "$HERE/config/99-robot-realtime.conf" /etc/security/limits.d/99-robot-realtime.conf

echo "== udev: /dev/robot_mcu"
install -m 0644 "$HERE/udev/99-robot-mcu.rules" /etc/udev/rules.d/99-robot-mcu.rules
if [[ $GPIO_UART -eq 1 ]]; then
  sed -i 's/^\(SUBSYSTEM=="tty", ATTRS{idVendor}=="0483"\)/#\1/; s/^#KERNEL=="ttyAMA0"/KERNEL=="ttyAMA0"/' \
    /etc/udev/rules.d/99-robot-mcu.rules
fi
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty || true

if [[ $GPIO_UART -eq 1 ]]; then
  echo "== GPIO UART (PL011 on GPIO14/15 -> /dev/ttyAMA0)"
  CFG="$BOOT/config.txt"
  backup "$CFG"
  add_line "$CFG" "enable_uart=1"
  add_line "$CFG" "dtoverlay=disable-bt"
  CMD="$BOOT/cmdline.txt"
  if grep -qE 'console=(serial0|ttyAMA0|ttyS0),[0-9]+' "$CMD"; then
    backup "$CMD"
    sed -i -E 's/console=(serial0|ttyAMA0|ttyS0),[0-9]+ ?//g' "$CMD"
  fi
  systemctl disable --now serial-getty@ttyAMA0.service serial-getty@ttyS0.service 2>/dev/null || true
  systemctl disable --now hciuart.service 2>/dev/null || true
  REBOOT=1
fi

if [[ -n "$ISOLATE_CPU" ]]; then
  echo "== Isolating CPU $ISOLATE_CPU"
  CMD="$BOOT/cmdline.txt"
  if ! grep -q "isolcpus=" "$CMD"; then
    backup "$CMD"
    sed -i "1 s/\$/ isolcpus=$ISOLATE_CPU nohz_full=$ISOLATE_CPU rcu_nocbs=$ISOLATE_CPU/" "$CMD"
    REBOOT=1
  else
    echo "   cmdline.txt already has isolcpus, leaving it unchanged"
  fi
  echo "   Set the cpu: $ISOLATE_CPU parameter for robot_core_bridge / robot_core_hardware."
fi

if [[ $GOVERNOR -eq 1 ]]; then
  echo "== CPU governor = performance"
  install -m 0644 "$HERE/systemd/cpu-performance.service" /etc/systemd/system/cpu-performance.service
  systemctl daemon-reload
  systemctl enable --now cpu-performance.service || true
fi

if [[ $SERVICE -eq 1 ]]; then
  echo "== Service robot-bringup@$USER_NAME (not enabled)"
  install -m 0644 "$HERE/systemd/robot-bringup@.service" /etc/systemd/system/robot-bringup@.service
  if [[ ! -f /etc/default/robot-bringup ]]; then
    sed "s#/home/ubuntu#$(getent passwd "$USER_NAME" | cut -d: -f6)#" "$HERE/config/robot-bringup.env" \
      > /etc/default/robot-bringup
  fi
  systemctl daemon-reload
  echo "   Edit /etc/default/robot-bringup, then: sudo systemctl enable --now robot-bringup@$USER_NAME"
fi

echo "== Real-time kernel"
if [[ -f /sys/kernel/realtime ]] && [[ "$(cat /sys/kernel/realtime)" == "1" ]]; then
  echo "   Running a PREEMPT_RT kernel."
else
  echo "   The current kernel is NOT PREEMPT_RT (a 50-200 Hz loop still works)."
  echo "   Ubuntu 26.04 has a raspi realtime kernel variant; read the official guide before installing:"
  echo "   https://documentation.ubuntu.com/real-time/  (do NOT install the generic build on the Pi)"
fi

echo
echo "Done. Log out and back in so $USER_NAME picks up the dialout and realtime groups."
[[ $REBOOT -eq 1 ]] && echo ">>> A reboot (sudo reboot) is required to apply the boot changes."
exit 0

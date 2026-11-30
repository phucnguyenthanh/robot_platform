#!/usr/bin/env bash
# Quick check that the companion computer is ready to run the robot. No sudo needed.
#   ./check_system.sh [DEVICE]       (default /dev/robot_mcu)
DEV="${1:-/dev/robot_mcu}"
DISTRO="${ROS_DISTRO:-lyrical}"
pass=0; warn=0; fail=0
ok()   { echo "  [OK]   $*"; pass=$((pass+1)); }
wr()   { echo "  [WARN] $*"; warn=$((warn+1)); }
bad()  { echo "  [FAIL] $*"; fail=$((fail+1)); }

echo "== Hardware / operating system"
model=$( { tr -d '\0' < /proc/device-tree/model; } 2>/dev/null || echo "unknown")
[[ "$model" == *"Raspberry Pi 4"* ]] && ok "$model" || wr "Model: $model (docs are written for the Pi 4)"
. /etc/os-release
[[ "${VERSION_CODENAME:-}" == "resolute" ]] && ok "$PRETTY_NAME" || wr "$PRETTY_NAME (Ubuntu 26.04 recommended)"
[[ "$(uname -m)" == "aarch64" ]] && ok "Architecture aarch64" || bad "Architecture $(uname -m): a 64-bit system is required"

echo "== Real time"
if [[ "$(cat /sys/kernel/realtime 2>/dev/null)" == "1" ]] || uname -v | grep -q PREEMPT_RT; then
  ok "Kernel PREEMPT_RT ($(uname -r))"
else
  wr "Regular kernel ($(uname -r)): fine for 50-200 Hz, higher jitter"
fi
rt=$(ulimit -r)
[[ "$rt" != "0" ]] && ok "max rtprio: $rt" || wr "No SCHED_FIFO permission (realtime group, log in again?)"
id -nG | grep -qw dialout && ok "Member of the dialout group" || bad "Not in the dialout group (cannot open the serial port)"
gov=$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null || echo "?")
[[ "$gov" == "performance" ]] && ok "CPU governor: performance" || wr "CPU governor: $gov"
grep -q isolcpus /proc/cmdline && ok "Isolated CPU: $(grep -o 'isolcpus=[^ ]*' /proc/cmdline)" || echo "  [--]   No isolated CPU (optional)"
if command -v vcgencmd >/dev/null 2>&1; then
  thr=$(vcgencmd get_throttled 2>/dev/null | cut -d= -f2)
  [[ "$thr" == "0x0" ]] && ok "No throttling/under-voltage" || wr "get_throttled=$thr (weak power supply or overheating)"
  echo "  [--]   Temperature: $(vcgencmd measure_temp 2>/dev/null | cut -d= -f2)"
fi

echo "== ROS 2"
[[ -f /opt/ros/$DISTRO/setup.bash ]] && ok "ROS 2 $DISTRO installed" || bad "/opt/ros/$DISTRO not found"
command -v rc_ctl >/dev/null 2>&1 && ok "rc_ctl: $(command -v rc_ctl)" || wr "rc_ctl not found (workspace sourced?)"

echo "== MCU connection ($DEV)"
if [[ -e "$DEV" ]]; then
  ok "$DEV -> $(readlink -f "$DEV")"
  if [[ -r "$DEV" && -w "$DEV" ]]; then ok "Read/write permission"; else bad "No read/write permission on $DEV"; fi
  if command -v rc_ctl >/dev/null 2>&1; then
    if out=$(rc_ctl -d "$DEV" ping 50 2>&1); then ok "$out"; else bad "rc_ctl ping: $out"; fi
  fi
else
  bad "No $DEV (MCU plugged in? udev rule? see: ls -l /dev/ttyACM* /dev/ttyAMA*)"
fi

echo
echo "Total: $pass OK, $warn WARN, $fail FAIL"
[[ $fail -eq 0 ]]

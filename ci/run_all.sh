#!/usr/bin/env bash
# Runs every automated check of robot_platform on a PC (no hardware, no ROS 2 needed).
#   ./ci/run_all.sh            ( add --tsan to also run ThreadSanitizer on rc_host )
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TSAN=0
[[ "${1:-}" == "--tsan" ]] && TSAN=1

echo "===== 1. MCU firmware (robot_core): build, test, report"
make -C "$ROOT/robot_core" report

echo "===== 2. rc_host: build -Werror + ASan/UBSan, tests against the virtual MCU"
cmake -S "$ROOT/rc_host" -B "$ROOT/rc_host/build" -DRC_HOST_WERROR=ON -DRC_HOST_BUILD_TESTS=ON \
      -DRC_HOST_SANITIZE=ON > /dev/null
cmake --build "$ROOT/rc_host/build" -j"$(nproc)"
"$ROOT/rc_host/build/rc_host_tests" --sim "$ROOT/rc_host/build/rc_sim" --ctl "$ROOT/rc_host/build/rc_ctl" \
      --json "$ROOT/rc_host/build/results_host.json"

if [[ $TSAN -eq 1 ]]; then
  echo "===== 2b. rc_host under ThreadSanitizer"
  cmake -S "$ROOT/rc_host" -B "$ROOT/rc_host/build_tsan" -DRC_HOST_WERROR=ON -DRC_HOST_BUILD_TESTS=ON \
        -DRC_HOST_TSAN=ON > /dev/null
  cmake --build "$ROOT/rc_host/build_tsan" -j"$(nproc)"
  # Kernels >= 6.5 randomise mmap with more bits than older TSan runtimes accept
  # ("FATAL: ThreadSanitizer: unexpected memory mapping"); run with ASLR disabled when possible.
  NOASLR=()
  if command -v setarch > /dev/null && setarch "$(uname -m)" -R true 2> /dev/null; then
    NOASLR=(setarch "$(uname -m)" -R)
  fi
  "${NOASLR[@]}" "$ROOT/rc_host/build_tsan/rc_host_tests" --sim "$ROOT/rc_host/build_tsan/rc_sim" \
        --ctl "$ROOT/rc_host/build_tsan/rc_ctl" 2> "$ROOT/rc_host/build_tsan/tsan.log"
  if grep -q "WARNING: ThreadSanitizer" "$ROOT/rc_host/build_tsan/tsan.log"; then
    echo "ThreadSanitizer detected a data race, see rc_host/build_tsan/tsan.log" >&2
    exit 1
  fi
fi

echo "===== 3. ROS 2 packages: syntax check with stub headers"
"$ROOT/ci/check_ros_syntax.sh"
python3 -m py_compile "$ROOT"/ros2/robot_core_bringup/launch/*.py
python3 - "$ROOT" <<'EOF'
import glob, sys, xml.dom.minidom, yaml
root = sys.argv[1]
for f in glob.glob(f'{root}/ros2/**/*.xml', recursive=True) + glob.glob(f'{root}/ros2/**/*.xacro', recursive=True) \
        + glob.glob(f'{root}/rc_host/package.xml'):
    xml.dom.minidom.parse(f)
for f in glob.glob(f'{root}/ros2/**/*.yaml', recursive=True):
    yaml.safe_load(open(f))
print('OK  XML/xacro/YAML valid')
EOF

echo "===== 4. Pi setup scripts"
for f in "$ROOT"/pi_setup/scripts/*.sh; do bash -n "$f"; echo "OK  ${f#$ROOT/}"; done

echo
echo "ALL AUTOMATED CHECKS PASSED"

"""
TC-SYS-*: system (end-to-end) tests. Runs the virtual MCU (build/rc_sim) and controls
it with RobotLink over a fake serial port (pty), exactly as with a real board plugged in.

    python3 tools/test_e2e.py --sim build/rc_sim --json build/results_e2e.json
"""
import argparse
import math
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rc_proto as P  # noqa: E402
from tc_py import Suite  # noqa: E402


class FdPort:
    """Minimal serial port over a file descriptor (replaces pyserial)."""

    def __init__(self, path):
        import termios
        import tty

        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        tty.setraw(self.fd)
        termios.tcflush(self.fd, termios.TCIOFLUSH)

    def read(self, n):
        try:
            return os.read(self.fd, n)
        except BlockingIOError:
            return b""

    def write(self, b):
        return os.write(self.fd, b)

    def close(self):
        os.close(self.fd)


def start(sim, robot):
    proc = subprocess.Popen([sim, robot], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    path = proc.stdout.readline().strip()
    return proc, P.RobotLink(FdPort(path), timeout=1.0)


def stop(proc, bot):
    bot.close()
    proc.terminate()
    proc.wait()


def leg_ik(x, y, z, l1=0.03, l2=0.06, l3=0.09):
    c = math.atan2(y, x)
    rr = math.hypot(x, y) - l1
    d2 = rr * rr + z * z
    d = math.sqrt(d2)
    f = math.atan2(z, rr) + math.acos((l2 * l2 + d2 - l3 * l3) / (2 * l2 * d))
    t = math.acos((l2 * l2 + l3 * l3 - d2) / (2 * l2 * l3)) - math.pi
    return c, f, t


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--sim", default="build/rc_sim")
    ap.add_argument("--json")
    a = ap.parse_args()
    s = Suite("e2e")

    proc, bot = start(a.sim, "hexapod")
    try:
        with s.case("TC-SYS-001", "Hexapod over serial: robot identification (INFO, JOINT_INFO, PING)"):
            info = bot.get_info()
            s.check(info["name"] == "hexapod" and info["profile"] == "legged", f"INFO {info}")
            s.check(len(bot.state.joints) == 18 and bot.state.joints[2]["name"] == "L1_tibia",
                    "18 JOINT_INFO with correct names")
            s.check(bot.ping()["proto"] == P.PROTOCOL_VERSION, "PING/PONG")

        with s.case("TC-SYS-002", "Hexapod over serial: foot control, read back via telemetry"):
            try:
                bot.feet([(0, 0.10, 0.0, -0.08)])
                s.check(False, "must be rejected before enable")
            except P.RobotError as e:
                s.check("STATE" in str(e), f"rejected before enable: {e}")
            bot.enable(True)
            bot.feet([(0, 0.10, 0.02, -0.08), (3, 0.10, -0.02, -0.08)])
            time.sleep(0.8)
            bot.poll()
            js = bot.state.joint_state
            c, f, t = leg_ik(0.10, 0.02, -0.08)
            s.check(js is not None and abs(js["position"][0] - c) < 1e-3 and abs(js["position"][1] - f) < 1e-3
                    and abs(js["position"][2] - t) < 1e-3, "leg 0 reaches the IK angles")
            s.check(bot.state.status["state"] == "ENABLED", "state ENABLED")

        with s.case("TC-SYS-003", "Hexapod over serial: sensors and E-stop"):
            s.check(0 in bot.state.sensors and abs(bot.state.sensors[0][0] - 0.55 * 13.2) < 0.01,
                    f"pin {bot.state.sensors.get(0)}")
            s.check(bot.state.sensors.get(1) == [0.0] * 6, "6 foot switches not touching")
            bot.estop()
            time.sleep(0.15)
            bot.poll()
            st = bot.state.status
            s.check(st["state"] == "FAULT" and "ESTOP_SW" in st["fault_names"], f"E-stop {st}")
            bot.clear_fault()
            bot.enable(True)
            s.check(True, "CLEAR_FAULT + ENABLE again succeeded")
    finally:
        stop(proc, bot)

    proc, bot = start(a.sim, "diffdrive")
    try:
        with s.case("TC-SYS-004", "Differential drive over serial: wheel velocity tracking"):
            info = bot.get_info()
            s.check(info["profile"] == "diff_drive" and info["n_joints"] == 2, "INFO")
            bot.enable(True)
            end = time.monotonic() + 1.5
            while time.monotonic() < end:
                bot.twist(0.3, 0.0)
                time.sleep(0.05)
            bot.poll()
            v = bot.state.joint_state["velocity"]
            target = 0.3 / 0.033
            s.check(abs(v[0] - target) < 0.1 * target and abs(v[1] - target) < 0.1 * target,
                    f"wheels ~{target:.2f} rad/s (measured {v[0]:.2f}, {v[1]:.2f})")

        with s.case("TC-SYS-005", "Differential drive over serial: stops by itself when the host stops sending"):
            time.sleep(0.6)
            bot.poll()
            st = bot.state.status
            s.check("CMD_TIMEOUT" in st["fault_names"] and st["state"] == "ENABLED", f"STATUS {st}")
            v = bot.state.joint_state["velocity"]
            s.check(abs(v[0]) < 1.0 and abs(v[1]) < 1.0, f"velocity ~0 (measured {v[0]:.2f}, {v[1]:.2f})")
            cleared, end = False, time.monotonic() + 0.5
            while time.monotonic() < end and not cleared:  # wait for the next STATUS (telemetry 20 Hz)
                bot.twist(0.1, 0.0)
                time.sleep(0.06)
                bot.poll()
                cleared = "CMD_TIMEOUT" not in bot.state.status["fault_names"]
            s.check(cleared, "a new command clears the timeout flag")
    finally:
        stop(proc, bot)

    s.write_json(a.json)
    return s.exit_code()


if __name__ == "__main__":
    sys.exit(main())

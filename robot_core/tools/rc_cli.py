#!/usr/bin/env python3
"""
rc_cli.py - Control robot_core from the command line for experiments.

    python3 rc_cli.py -p /dev/ttyACM0 info
    python3 rc_cli.py -p /dev/ttyACM0 enable
    python3 rc_cli.py -p /dev/ttyACM0 joint 0 0.3          # joint 0 to 0.3 rad
    python3 rc_cli.py -p /dev/ttyACM0 twist 0.2 0.0 -t 3    # drive at 0.2 m/s for 3 s
    python3 rc_cli.py -p /dev/ttyACM0 foot 0 0.10 0.0 -0.08 # leg 0 to (x,y,z)
    python3 rc_cli.py -p /dev/ttyACM0 watch                 # in telemetry
    python3 rc_cli.py -p /dev/ttyACM0 estop | clear | disable
"""
import argparse
import sys
import time

from rc_proto import MODE_POSITION, MODE_VELOCITY, RobotError, RobotLink


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", required=True)
    ap.add_argument("-b", "--baud", type=int, default=921600)
    ap.add_argument("-t", "--time", type=float, default=0.0, help="hold the command for N seconds (resent repeatedly)")
    ap.add_argument("cmd")
    ap.add_argument("args", nargs="*", type=float)
    a = ap.parse_args()

    bot = RobotLink(a.port, a.baud)
    try:
        if a.cmd == "info":
            info = bot.get_info()
            print(f"{info['name']}  profile={info['profile']}  {info['control_hz']} Hz  proto v{info['proto']}")
            for j in bot.state.joints:
                print(f"  [{j['index']:2}] {j['name']:<14} mode={j['mode']}  "
                      f"[{j['min']:+.3f}, {j['max']:+.3f}]  vmax={j['max_vel']:.2f}")
        elif a.cmd == "enable":
            bot.enable(True)
        elif a.cmd == "disable":
            bot.enable(False)
        elif a.cmd == "estop":
            bot.estop()
        elif a.cmd == "clear":
            bot.clear_fault()
        elif a.cmd in ("joint", "jvel", "twist", "foot"):
            def send():
                if a.cmd == "joint":
                    bot.set_joints([(int(a.args[0]), MODE_POSITION, a.args[1])])
                elif a.cmd == "jvel":
                    bot.set_joints([(int(a.args[0]), MODE_VELOCITY, a.args[1])])
                elif a.cmd == "twist":
                    bot.twist(a.args[0], a.args[1])
                else:
                    bot.feet([(int(a.args[0]), a.args[1], a.args[2], a.args[3])])
            send()
            end = time.monotonic() + a.time
            while time.monotonic() < end:  # resend so the command-loss timeout does not trigger
                time.sleep(0.1)
                send()
            if a.cmd == "twist" and a.time > 0:
                bot.twist(0.0, 0.0)
        elif a.cmd == "watch":
            while True:
                bot.poll()
                st, js = bot.state.status, bot.state.joint_state
                if st and js:
                    pos = " ".join(f"{p:+.2f}" for p in js["position"][:8])
                    print(f"\r{st['state']:<9} {','.join(st['fault_names']) or '-':<12} {pos}   ",
                          end="", flush=True)
                time.sleep(0.05)
        else:
            print("invalid command", file=sys.stderr)
            return 2
    except RobotError as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        pass
    finally:
        bot.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

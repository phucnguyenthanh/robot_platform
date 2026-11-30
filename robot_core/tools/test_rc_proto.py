"""TC-HST-*: host-side Python library (rc_proto.py).

    python3 tools/test_rc_proto.py --vectors build/vectors.txt --json build/results_py.json
"""
import argparse
import os
import random
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rc_proto as P  # noqa: E402
from tc_py import Suite  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--vectors")
    ap.add_argument("--json")
    a = ap.parse_args()
    s = Suite("python")

    with s.case("TC-HST-001", "Python CRC16 and COBS match the spec"):
        s.check(P.crc16(b"123456789") == 0x29B1, "crc16 check value")
        rng = random.Random(1)
        for n in (1, 2, 253, 254, 255, 256, 508, 509, 600):
            for kind in range(3):
                data = bytes(rng.randrange(256) if kind == 0 else
                             (rng.randrange(1, 256) if kind == 1 else 0) for _ in range(n))
                enc = P.cobs_encode(data)
                s.check(0 not in enc and P.cobs_decode(enc) == data, f"cobs n={n} kind={kind}")

    with s.case("TC-HST-002", "Python frames byte-identical to C firmware frames"):
        vec = {}
        if a.vectors and os.path.exists(a.vectors):
            vec = dict(line.split() for line in open(a.vectors) if line.strip())
        s.check(len(vec) >= 5, f"vector file from the C tests exists ({a.vectors})")
        mine = {
            "ping": P.frame_encode(P.msg_ping(1)),
            "joints": P.frame_encode(P.msg_joint_targets(7, [(0, 0, 0.5), (5, 0, -1.25)])),
            "twist": P.frame_encode(P.msg_twist(9, 0.3, -0.2)),
            "feet": P.frame_encode(P.msg_feet(10, [(2, 0.1, 0.0, -0.08)])),
        }
        for k, v in mine.items():
            s.check(vec.get(k) == v.hex(), f"vector {k}: C={vec.get(k)} py={v.hex()}")

    with s.case("TC-HST-003", "Decoding MCU -> host messages"):
        vec = {}
        if a.vectors and os.path.exists(a.vectors):
            vec = dict(line.split() for line in open(a.vectors) if line.strip())
        if s.check("ack" in vec, "ACK vector from C exists"):
            ack = P.parse(P.frame_decode(bytes.fromhex(vec["ack"])[:-1]))
            s.check(ack["type"] == P.ACK and ack["seq_echo"] == 5 and ack["err_name"] == "STATE",
                    f"ACK from C: {ack}")
        js = bytes([P.JOINT_STATE, 1]) + struct.pack("<IB", 1234, 2) + struct.pack("<ffff", 0.1, 0.2, -0.3, 0.0)
        m = P.parse(js)
        s.check(m["t_ms"] == 1234 and abs(m["position"][1] + 0.3) < 1e-6, "JOINT_STATE")
        st = P.parse(bytes([P.STATUS, 2, 2]) + struct.pack("<HII", 0x5, 10, 1))
        s.check(st["state"] == "FAULT" and st["fault_names"] == ["ESTOP_HW", "CMD_TIMEOUT"], "STATUS")
        sd = P.parse(bytes([P.SENSOR_DATA, 3]) + struct.pack("<IBBB", 9, 1, 1, 2) + struct.pack("<ff", 1.5, -1))
        s.check(sd["sensors"] == {1: [1.5, -1.0]}, "SENSOR_DATA")
        jc = P.parse(bytes([P.JOINT_CALIB, 4, 2]) + struct.pack("<bfbf", -1, 0.25, 1, 0.0))
        s.check(jc["calib"] == [(-1, 0.25), (1, 0.0)], "JOINT_CALIB")
        sc = P.msg_set_joint_calib(7, [(3, -1, 0.5)])
        s.check(sc == bytes([P.SET_JOINT_CALIB, 7, 1, 3, 0xFF]) + struct.pack("<f", 0.5), "SET_JOINT_CALIB")

    with s.case("TC-HST-004", "FrameSplitter drops bad frames and resynchronises"):
        sp = P.FrameSplitter()
        stream = P.frame_encode(P.msg_ping(3)) + b"\x11\x22\x00" + P.frame_encode(P.msg_enable(4, True))
        out = sp.feed(stream[:5]) + sp.feed(stream[5:])  # split the stream arbitrarily
        s.check(len(out) == 2 and sp.bad == 1, f"2 good frames, 1 bad (got {len(out)}, {sp.bad})")
        s.check(out[1] == P.msg_enable(4, True), "contents of frame 2")

    s.write_json(a.json)
    return s.exit_code()


if __name__ == "__main__":
    sys.exit(main())

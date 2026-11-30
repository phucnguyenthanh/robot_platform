"""
rc_proto.py - Host-side library (PC / Raspberry Pi) for talking to the robot_core firmware.

Standard library only; RobotLink alone needs pyserial (pip install pyserial).
Intended as the basis for a future ROS 2 node (bridge): the node only needs to call RobotLink.

Example:
    from rc_proto import RobotLink, MODE_POSITION
    bot = RobotLink("/dev/ttyACM0")
    print(bot.get_info())
    bot.enable(True)
    bot.set_joints([(0, MODE_POSITION, 0.3)])
    bot.twist(0.2, 0.0)            # differential drive
    bot.feet([(0, 0.10, 0.0, -0.08)])  # legged robot
"""
from __future__ import annotations

import struct
import time
from dataclasses import dataclass, field

PROTOCOL_VERSION = 1

# Message types (match rc_protocol.h)
PING, ENABLE, JOINT_TARGETS, PROFILE_CMD = 0x01, 0x02, 0x03, 0x04
SET_TELEMETRY, ESTOP, CLEAR_FAULT, GET_INFO = 0x05, 0x06, 0x07, 0x08
SET_JOINT_CALIB, GET_JOINT_CALIB = 0x09, 0x0A
ACK, PONG, STATUS, JOINT_STATE = 0x80, 0x81, 0x82, 0x83
SENSOR_DATA, INFO, JOINT_INFO, JOINT_CALIB = 0x84, 0x85, 0x86, 0x87

MODE_POSITION, MODE_VELOCITY, MODE_EFFORT = 0, 1, 2

DIFF_CMD_TWIST = 1
LEGGED_CMD_FOOT_TARGETS = 1

ERRORS = {
    0: "OK", -1: "PARAM", -2: "RANGE", -3: "STATE", -4: "HW",
    -5: "CRC", -6: "FRAME", -7: "UNSUPPORTED", -8: "NOMEM",
}
STATES = {0: "DISABLED", 1: "ENABLED", 2: "FAULT"}
FAULTS = {1: "ESTOP_HW", 2: "ESTOP_SW", 4: "CMD_TIMEOUT", 8: "DRIVER"}


# ---------------------------------------------------------------------------
# CRC16-CCITT, COBS, framing
# ---------------------------------------------------------------------------
def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if (crc & 0x8000) else (crc << 1)
            crc &= 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    out = bytearray([0])
    code_idx, code = 0, 1
    for b in data:
        if b == 0:
            out[code_idx] = code
            code_idx, code = len(out), 1
            out.append(0)
            continue
        out.append(b)
        code += 1
        if code == 0xFF:
            out[code_idx] = code
            code_idx, code = len(out), 1
            out.append(0)
    out[code_idx] = code
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        i += 1
        if code == 0 or i + code - 1 > len(data):
            raise ValueError("corrupt COBS")
        out += data[i:i + code - 1]
        i += code - 1
        if code != 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def frame_encode(payload: bytes) -> bytes:
    body = payload + struct.pack("<H", crc16(payload))
    return cobs_encode(body) + b"\x00"


def frame_decode(frame: bytes) -> bytes:
    """frame: data between two 0x00 bytes (excluding the 0x00)."""
    raw = cobs_decode(frame)
    if len(raw) < 3:
        raise ValueError("frame too short")
    payload, crc = raw[:-2], struct.unpack("<H", raw[-2:])[0]
    if crc16(payload) != crc:
        raise ValueError("bad CRC")
    return payload


class FrameSplitter:
    """Takes a byte stream, returns the list of valid payloads."""

    def __init__(self) -> None:
        self.buf = bytearray()
        self.bad = 0

    def feed(self, data: bytes) -> list[bytes]:
        out = []
        for b in data:
            if b != 0:
                self.buf.append(b)
                continue
            if self.buf:
                try:
                    out.append(frame_decode(bytes(self.buf)))
                except ValueError:
                    self.bad += 1
            self.buf.clear()
        return out


# ---------------------------------------------------------------------------
# Building host -> MCU payloads
# ---------------------------------------------------------------------------
def msg_ping(seq: int) -> bytes:
    return bytes([PING, seq & 0xFF])


def msg_enable(seq: int, on: bool) -> bytes:
    return bytes([ENABLE, seq & 0xFF, 1 if on else 0])


def msg_joint_targets(seq: int, targets) -> bytes:
    """targets: [(joint, mode, value), ...]"""
    p = bytearray([JOINT_TARGETS, seq & 0xFF, len(targets)])
    for j, mode, val in targets:
        p += struct.pack("<BBf", j, mode, val)
    return bytes(p)


def msg_profile(seq: int, cmd: int, data: bytes = b"") -> bytes:
    return bytes([PROFILE_CMD, seq & 0xFF, cmd]) + data


def msg_twist(seq: int, v: float, w: float) -> bytes:
    return msg_profile(seq, DIFF_CMD_TWIST, struct.pack("<ff", v, w))


def msg_feet(seq: int, feet) -> bytes:
    """feet: [(leg, x, y, z), ...] in metres, in each leg's own frame."""
    data = bytearray([len(feet)])
    for leg, x, y, z in feet:
        data += struct.pack("<Bfff", leg, x, y, z)
    return msg_profile(seq, LEGGED_CMD_FOOT_TARGETS, bytes(data))


def msg_set_telemetry(seq: int, hz: int) -> bytes:
    return bytes([SET_TELEMETRY, seq & 0xFF]) + struct.pack("<H", hz)


def msg_simple(seq: int, type_: int) -> bytes:
    return bytes([type_, seq & 0xFF])


def msg_set_joint_calib(seq: int, calib) -> bytes:
    """calib: [(joint, direction (+1/-1), offset), ...]. Accepted only while the robot is not ENABLED."""
    p = bytearray([SET_JOINT_CALIB, seq & 0xFF, len(calib)])
    for j, d, off in calib:
        p += struct.pack("<Bbf", j, d, off)
    return bytes(p)


# ---------------------------------------------------------------------------
# Decoding MCU -> host
# ---------------------------------------------------------------------------
def _str(p: bytes, i: int) -> tuple[str, int]:
    n = p[i]
    return p[i + 1:i + 1 + n].decode("utf-8", "replace"), i + 1 + n


def parse(p: bytes) -> dict:
    t, seq = p[0], p[1]
    m: dict = {"type": t, "seq": seq}
    if t == ACK:
        m["seq_echo"] = p[2]
        m["err"] = struct.unpack("<b", p[3:4])[0]
        m["err_name"] = ERRORS.get(m["err"], "?")
    elif t == PONG:
        m["proto"], m["uptime_ms"] = struct.unpack("<BI", p[2:7])
    elif t == STATUS:
        st, faults, ok, bad = struct.unpack("<BHII", p[2:13])
        m.update(state=STATES.get(st, st), faults=faults, rx_ok=ok, rx_bad=bad,
                 fault_names=[n for b, n in FAULTS.items() if faults & b])
    elif t == JOINT_STATE:
        m["t_ms"], n = struct.unpack("<IB", p[2:7])
        vals = struct.unpack("<" + "ff" * n, p[7:7 + 8 * n])
        m["position"] = list(vals[0::2])
        m["velocity"] = list(vals[1::2])
    elif t == SENSOR_DATA:
        m["t_ms"], n = struct.unpack("<IB", p[2:7])
        i, sensors = 7, {}
        for _ in range(n):
            idx, k = p[i], p[i + 1]
            sensors[idx] = list(struct.unpack("<" + "f" * k, p[i + 2:i + 2 + 4 * k]))
            i += 2 + 4 * k
        m["sensors"] = sensors
    elif t == INFO:
        m["proto"], m["n_joints"], m["n_sensors"], m["control_hz"] = struct.unpack("<BBBH", p[2:7])
        m["name"], i = _str(p, 7)
        m["profile"], _ = _str(p, i)
    elif t == JOINT_INFO:
        m["index"], m["mode"], m["min"], m["max"], m["max_vel"] = struct.unpack("<BBfff", p[2:16])
        m["name"], _ = _str(p, 16)
    elif t == JOINT_CALIB:
        n = p[2]
        m["calib"] = [struct.unpack("<bf", p[3 + 5 * k:8 + 5 * k]) for k in range(n)]
    return m


# ---------------------------------------------------------------------------
# Serial connection
# ---------------------------------------------------------------------------
@dataclass
class RobotState:
    info: dict | None = None
    joints: list = field(default_factory=list)
    status: dict | None = None
    joint_state: dict | None = None
    sensors: dict = field(default_factory=dict)


class RobotError(RuntimeError):
    pass


class RobotLink:
    def __init__(self, port, baud: int = 921600, timeout: float = 0.5):
        """port: port name ("/dev/ttyACM0", "COM5") or an object with read(n)/write(b)/close()."""
        if isinstance(port, str):
            import serial  # pyserial, only needed for a real port

            self.ser = serial.Serial(port, baud, timeout=0)
        else:
            self.ser = port
        self.timeout = timeout
        self.split = FrameSplitter()
        self.seq = 0
        self.state = RobotState()

    def close(self) -> None:
        self.ser.close()

    def _next_seq(self) -> int:
        self.seq = (self.seq + 1) & 0xFF
        return self.seq

    def poll(self) -> list[dict]:
        """Read every pending message, update self.state, return the list of messages."""
        msgs = [parse(p) for p in self.split.feed(self.ser.read(4096))]
        for m in msgs:
            t = m["type"]
            if t == STATUS:
                self.state.status = m
            elif t == JOINT_STATE:
                self.state.joint_state = m
            elif t == SENSOR_DATA:
                self.state.sensors.update(m["sensors"])
        return msgs

    def _wait(self, seq: int, types: set[int], done=None) -> list[dict]:
        """Wait for reply messages with the same seq. done(got) -> True to stop early."""
        if done is None:
            def done(got):
                return any(m["type"] in (ACK, PONG) for m in got)
        got, end = [], time.monotonic() + self.timeout
        while time.monotonic() < end:
            for m in self.poll():
                if m["type"] in types and m["seq"] == seq:
                    got.append(m)
            if got and done(got):
                return got
            time.sleep(0.002)
        return got

    def _cmd(self, payload: bytes) -> None:
        self.ser.write(frame_encode(payload))
        res = self._wait(payload[1], {ACK})
        if not res:
            raise RobotError("no ACK received")
        if res[0]["err"] != 0:
            raise RobotError(f"MCU rejected the command: {res[0]['err_name']}")

    # ---- API ------------------------------------------------------------
    def ping(self) -> dict:
        s = self._next_seq()
        self.ser.write(frame_encode(msg_ping(s)))
        res = self._wait(s, {PONG})
        if not res:
            raise RobotError("no PONG")
        return res[0]

    def get_info(self) -> dict:
        s = self._next_seq()
        self.ser.write(frame_encode(msg_simple(s, GET_INFO)))
        def done(got):
            info = next((m for m in got if m["type"] == INFO), None)
            return info is not None and sum(m["type"] == JOINT_INFO for m in got) >= info["n_joints"]

        msgs = self._wait(s, {INFO, JOINT_INFO}, done)
        info = next((m for m in msgs if m["type"] == INFO), None)
        if info is None:
            raise RobotError("no INFO")
        self.state.info = info
        self.state.joints = sorted((m for m in msgs if m["type"] == JOINT_INFO),
                                   key=lambda m: m["index"])
        return info

    def enable(self, on: bool = True) -> None:
        self._cmd(msg_enable(self._next_seq(), on))

    def set_joints(self, targets) -> None:
        self._cmd(msg_joint_targets(self._next_seq(), targets))

    def twist(self, v: float, w: float) -> None:
        self._cmd(msg_twist(self._next_seq(), v, w))

    def feet(self, feet) -> None:
        self._cmd(msg_feet(self._next_seq(), feet))

    def set_telemetry(self, hz: int) -> None:
        self._cmd(msg_set_telemetry(self._next_seq(), hz))

    def estop(self) -> None:
        self._cmd(msg_simple(self._next_seq(), ESTOP))

    def clear_fault(self) -> None:
        self._cmd(msg_simple(self._next_seq(), CLEAR_FAULT))

    def set_calibration(self, calib) -> None:
        """calib: [(joint, direction, offset), ...]; the robot must not be ENABLED."""
        self._cmd(msg_set_joint_calib(self._next_seq(), calib))

    def get_calibration(self) -> list[tuple[int, float]]:
        """[(direction, offset), ...] for every joint, in index order."""
        s = self._next_seq()
        self.ser.write(frame_encode(msg_simple(s, GET_JOINT_CALIB)))
        res = self._wait(s, {JOINT_CALIB}, lambda got: bool(got))
        if not res:
            raise RobotError("no JOINT_CALIB")
        return res[0]["calib"]

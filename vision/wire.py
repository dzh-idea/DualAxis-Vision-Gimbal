"""Pi/MCU v1 wire format. Importable without serial or OpenCV."""
from binascii import crc_hqx
from enum import IntEnum
from numbers import Integral, Real
from typing import NamedTuple
import math
import struct
import time


class Kind(IntEnum):
    HEARTBEAT = 1
    TARGET = 2
    MODE = 3
    STOP = 4
    CLEAR = 5
    ACK = 6
    TELEMETRY = 7


class Mode(IntEnum):
    DISARMED = 0
    DRY_RUN = 1
    HOLD = 2
    TRACK = 3
    SCAN = 4
    ENDURANCE = 5
    FAULT = 6
    ROTATE = 7


class Packet(NamedTuple):
    kind: Kind
    seq: int
    time_ms: int
    payload: bytes


MAGIC = b"\xA5\x5A"
HEADER = struct.Struct("<2sBBHHI")
ACK = struct.Struct("<HBBI")
TARGET = struct.Struct("<IffBH")
MODE = struct.Struct("<BI")
TELEMETRY = struct.Struct("<BBI6fHHHB12I4fBii")
FIELDS = ("mode fault token yaw_deg pitch_deg cmd_yaw_deg cmd_pitch_deg "
          "imu_yaw_deg imu_pitch_deg imu_age_ms feedback_age_ms point phase "
          "imu_count control_count pair_count yaw_count pitch_count timeouts "
          "jitter_us missed reset_flags link_errors skew_us sensor_errors "
          "qw qx qy qz flags raw_yaw_tenths raw_pitch_tenths").split()
SIZES = {Kind.HEARTBEAT: 0, Kind.TARGET: TARGET.size, Kind.MODE: MODE.size,
         Kind.STOP: 0, Kind.CLEAR: 0, Kind.ACK: ACK.size, Kind.TELEMETRY: TELEMETRY.size}


def encode(kind, seq, time_ms, payload=b""):
    if any(isinstance(v, bool) or not isinstance(v, Integral) for v in (kind, seq, time_ms)):
        raise ValueError("Packet fields must be integers")
    if not 0 <= seq <= 0xffff or not 0 <= time_ms <= 0xffffffff:
        raise ValueError("Packet field out of range")
    if len(payload) != SIZES[Kind(kind)]:
        raise ValueError("Invalid payload length")
    body = HEADER.pack(MAGIC, 1, kind, len(payload), seq, time_ms) + payload
    return body + struct.pack("<H", crc_hqx(body[2:], 0xffff))


def decode(packet):
    if packet.kind == Kind.ACK:
        return dict(zip(("seq", "kind", "status", "token"), ACK.unpack(packet.payload)))
    if packet.kind == Kind.TELEMETRY:
        return dict(zip(FIELDS, TELEMETRY.unpack(packet.payload)), time_ms=packet.time_ms)
    if packet.kind == Kind.TARGET:
        return dict(zip(("frame_id", "dyaw_deg", "dpitch_deg", "valid", "age_ms"),
                        TARGET.unpack(packet.payload)))
    if packet.kind == Kind.MODE:
        return dict(zip(("mode", "token"), MODE.unpack(packet.payload)))
    return {}


def finite_number(value):
    if isinstance(value, bool) or not isinstance(value, Real):
        return False
    try:
        return math.isfinite(value)
    except (ValueError, OverflowError):
        return False


def frame_number(value):
    if isinstance(value, bool) or not isinstance(value, Integral) or value < 0:
        raise ValueError("Frame id must be a non-negative integer")
    return int(value)


def valid_flag(value):
    # CSV and detector adapters may use integer zero/one, never truthy text.
    if not isinstance(value, Integral) or value not in (0, 1):
        raise ValueError("Validity flag must be boolean or integer zero/one")
    return bool(value)


class Sender:
    def __init__(self, clock_ms=None):
        self.clock = clock_ms or (lambda: time.monotonic_ns() // 1_000_000)
        self.seq = 0

    def send(self, kind, data=b""):
        seq = (self.seq + 1) & 0xffff
        stamp = self.clock()
        if not finite_number(stamp) or stamp < 0:
            raise ValueError("Invalid sender clock")
        packet = encode(kind, seq, int(stamp) & 0xffffffff, data)
        self.seq = seq
        return packet

    def heartbeat(self):
        return self.send(Kind.HEARTBEAT)

    def mode(self, mode, token=0):
        if (any(isinstance(v, bool) or not isinstance(v, Integral) for v in (mode, token))
                or not 0 <= token <= 0xffffffff):
            raise ValueError("Invalid mode or token")
        return self.send(Kind.MODE, MODE.pack(Mode(mode), token))

    def stop(self):
        return self.send(Kind.STOP)

    def clear(self):
        return self.send(Kind.CLEAR)

    def target(self, frame_id, dyaw_deg, dpitch_deg, valid=True, age_ms=0):
        frame_id = frame_number(frame_id)
        valid = valid_flag(valid)
        if not valid:
            dyaw_deg = dpitch_deg = 0
        if (not all(finite_number(v) for v in (dyaw_deg, dpitch_deg, age_ms))
                or age_ms < 0 or max(abs(float(dyaw_deg)), abs(float(dpitch_deg))) > 3.4028234663852886e38):
            raise ValueError("Invalid target or age")
        return self.send(Kind.TARGET, TARGET.pack(frame_id & 0xffffffff, dyaw_deg,
                         dpitch_deg, bool(valid), min(65535, math.ceil(age_ms))))


class Parser:
    def __init__(self):
        self.buf = bytearray()
        self.errors = 0

    def feed(self, data):
        self.buf.extend(data)
        packets = []
        b = self.buf
        while len(b) >= 2:
            pos = b.find(MAGIC)
            if pos < 0:
                del b[:len(b) - int(b[-1] == MAGIC[0])]
                break
            del b[:pos]
            if len(b) < HEADER.size:
                break
            _, version, k, size, seq, t = HEADER.unpack_from(b)
            total = HEADER.size + size + 2
            if version == 1 and size == SIZES.get(k):
                if len(b) < total:
                    break
                if crc_hqx(b[2:total-2], 0xffff) == int.from_bytes(b[total-2:total], "little"):
                    packets.append(Packet(Kind(k), seq, t, bytes(b[12:total-2])))
                    del b[:total]
                    continue
            del b[0]
            self.errors += 1
        return packets

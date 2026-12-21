"""Use actual serialized packets in both directions, with a virtual clock."""
import ctypes as c
from functools import lru_cache

from tools.build_host import shared
from vision.wire import Mode, Sender, Parser, decode


@lru_cache(maxsize=1)
def library():
    lib = c.CDLL(str(shared()))
    ptr = c.c_void_p
    for name, args, result in [
        ("sensor_create", [c.c_uint32], ptr),
        ("sensor_step", [ptr, c.c_uint32, c.c_uint32, c.c_uint32,
                         c.POINTER(c.c_float), c.POINTER(c.c_double)], c.c_int),
        ("create", [], ptr), ("free", [ptr], None),
        ("advance", [ptr, c.c_uint, c.c_double], None),
        ("faults", [ptr, c.c_int], None),
        ("fixture", [ptr], c.c_size_t),
        ("rx", [ptr, c.c_char_p, c.c_size_t, ptr], c.c_size_t),
        ("read", [ptr, ptr, ptr], c.c_size_t)
    ]:
        func = getattr(lib, "rig_" + name)
        func.argtypes, func.restype = args, result
    return lib


class Rig:
    def __init__(self):
        self.lib = library()
        self.ptr = self.lib.rig_create()
        if not self.ptr:
            raise MemoryError()
        self.now = self.beat = 0
        self.tx = Sender(lambda: self.now)
        self.rx = Parser()
        self.buf = c.create_string_buffer(128)
        self.extra = (c.c_double * 5)()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.lib.rig_free(self.ptr)
        self.ptr = None

    def inject(self, flags):
        # 1/2 drop yaw/pitch, 4 drop IMU, 8 corrupt BCC, 16 NaN, 32 stall
        self.lib.rig_faults(self.ptr, flags)

    def feed(self, data):
        buf = c.create_string_buffer(2*len(data)+256)
        n = self.lib.rig_rx(self.ptr, data, len(data), buf)
        return [decode(p) for p in self.rx.feed(buf.raw[:n])]

    def send(self, data):
        ack, = self.feed(data)
        if ack["status"] or ack["seq"] != self.tx.seq:
            raise RuntimeError(f"Rejected request: {ack}")
        return ack

    def start(self, mode):
        token = self.send(self.tx.stop())["token"]
        if mode != Mode.DISARMED:
            self.send(self.tx.mode(mode, token))
        self.beat = self.now

    def target(self, frame_id, dyaw_deg, dpitch_deg, valid=True, age_ms=0):
        self.send(self.tx.target(frame_id, dyaw_deg, dpitch_deg, valid, age_ms))

    def state(self):
        n = self.lib.rig_read(self.ptr, self.buf, self.extra)
        data = decode(self.rx.feed(self.buf.raw[:n])[0])
        if self.extra[4]:
            raise RuntimeError("Mock F32C detected bad framing, timing or setup order")
        data.update(time_ms=data["time_ms"]-2200,
                    truth_yaw_deg=self.extra[0], truth_pitch_deg=self.extra[1])
        return data

    def step(self, ms=10, base_yaw_deg=0., heartbeat=True):
        if not isinstance(ms, int) or ms < 0:
            raise ValueError("ms must be a nonnegative integer")
        while ms:
            if heartbeat and self.tx.seq and self.now-self.beat >= 100:
                self.send(self.tx.heartbeat())
                self.beat = self.now
            n = min(100, ms)
            self.lib.rig_advance(self.ptr, n, base_yaw_deg)
            self.now += n
            ms -= n
        return self.state()

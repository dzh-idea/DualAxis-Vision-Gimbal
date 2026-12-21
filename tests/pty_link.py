"""Linux only. Exercise the production UART client on a private pseudo-terminal."""
import ctypes
import os
import select
import sys
import unittest
from contextlib import ExitStack

import serial

from tests.rig import Rig
from vision.link import Link, open_port
from vision.wire import Kind, Mode


class VirtualCable:
    """Pass actual serial bytes to the C firmware, with a virtual clock."""

    def __init__(self, port, master, rig):
        self.port, self.master, self.rig = port, master, rig

    @property
    def in_waiting(self):
        return self.port.in_waiting

    def read(self, size):
        return self.port.read(size)

    def write(self, frame):
        n = self.port.write(frame)
        raw = bytearray()
        while len(raw) < n:
            if not select.select([self.master], [], [], .5)[0]:
                raise TimeoutError("PTY master received a partial command")
            part = os.read(self.master, n - len(raw))
            if not part:
                raise OSError("PTY master closed during transfer")
            raw.extend(part)
        if raw != frame:
            raise OSError("Serial bytes changed in transit")
        out = ctypes.create_string_buffer(512)
        size = self.rig.lib.rig_rx(self.rig.ptr, bytes(raw), len(raw), out)
        if size != 22:
            raise ValueError(f"Expected one ACK, received {size} bytes")
        self._reply(out.raw[:6])
        self._reply(out.raw[6:size])
        return n

    def _reply(self, data):
        if os.write(self.master, data) != len(data):
            raise OSError("Short PTY response")

    def advance(self):
        state = self.rig.step(40, heartbeat=False)
        size = self.rig.lib.rig_read(self.rig.ptr, self.rig.buf, self.rig.extra)
        if size != 124:
            raise ValueError("Wrong telemetry length")
        self._reply(self.rig.buf.raw[:size])
        if not select.select([self.port.fileno()], [], [], .5)[0]:
            raise TimeoutError("No serial response")
        return state


class SerialIntegration(unittest.TestCase):
    def test_private_terminal(self):
        import termios

        with ExitStack() as devices, Rig() as rig:
            master, slave = os.openpty()
            devices.callback(os.close, slave)
            master_cleanup = devices.enter_context(ExitStack())
            master_cleanup.callback(os.close, master)
            path = os.ttyname(slave)
            self.assertTrue(path.startswith("/dev/pts/"))
            port = devices.enter_context(open_port(path))
            self.assertEqual((port.baudrate, port.bytesize, port.parity, port.stopbits),
                             (115200, 8, "N", 1))
            self.assertEqual(termios.tcgetattr(slave)[4], termios.B115200)
            events = []
            cable = VirtualCable(port, master, rig)
            link = Link(cable, lambda key, row: events.append((key, row)), lambda: rig.now / 1000)
            link.begin("dry_run")
            for _ in range(7):
                link.poll()
                state = cable.advance()
            link.poll()
            self.assertEqual((state["pair_count"], state["fault"]), (0, 0))
            link.stop()
            link.begin("track")
            for i in range(16):
                link.poll()
                link.target(dict(frame_id=i, valid=i < 9, capture_s=rig.now / 1000,
                                 dyaw_deg=1.25, dpitch_deg=-1.25))
                state = cable.advance()
            link.poll()
            self.assertGreater(state["yaw_deg"], .5)
            self.assertLess(state["pitch_deg"], -.5)
            self.assertEqual(state["fault"], 0)
            self.assertGreater(state["pair_count"], 30)
            self.assertFalse(state["flags"] & 8)
            link.stop()
            self.assertEqual(rig.state()["mode"], Mode.DISARMED)
            acks = [row for key, row in events if key == "link"]
            self.assertEqual(sum(row["kind"] == Kind.TARGET for row in acks), 16)
            self.assertTrue(all(row["status"] == 0 for row in acks))
            print(f"Virtual 115200 8N1 link, {len(acks)} ACKs, "
                  f"{state['pair_count']} paired commands, STOP disarmed both axes.")
            master_cleanup.close()
            with self.assertRaises((serial.SerialException, OSError, TimeoutError)):
                link.stop()
            print("Cable disconnect detected.")


if __name__ == "__main__":
    if not sys.platform.startswith("linux"):
        raise SystemExit("The private PTY check requires Linux.")
    unittest.main(verbosity=2)

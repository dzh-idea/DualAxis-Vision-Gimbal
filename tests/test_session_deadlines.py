"""Detect replay across sessions, stalled virtual clocks, and frame accounting errors."""
import unittest
from unittest.mock import Mock, patch

from vision import wire
from vision.link import Link


class SenderIntegrity(unittest.TestCase):
    def test_bad_payload_preserves_sequence(self):
        s = wire.Sender()
        s.seq = 65535
        with self.assertRaises(ValueError):
            s.send(wire.Kind.STOP, b"x")
        self.assertEqual(s.seq, 65535)
        self.assertEqual(wire.Parser().feed(s.stop())[0].seq, 0)

    def test_clock_read_failure_preserves_sequence(self):
        s = wire.Sender(Mock(side_effect=OSError("clock")))
        with self.assertRaises(OSError):
            s.heartbeat()
        self.assertEqual(s.seq, 0)

    def test_boolean_fields_are_not_packet_ids_or_tokens(self):
        s = wire.Sender()
        for fn in (lambda: s.mode(True), lambda: s.mode(wire.Mode.TRACK, True),
                   lambda: s.send(True), lambda: wire.encode(1, False, 0),
                   lambda: wire.encode(1, 3, True)):
            with self.subTest(fn=fn), self.assertRaises(ValueError):
                fn()
        self.assertEqual(s.seq, 0)


class LinkIntegrity(unittest.TestCase):
    def setUp(self):
        self.port = Mock(in_waiting=0)
        self.port.read.return_value = b""
        self.port.write.side_effect = len
        self.link = Link(self.port, lambda *args: None, lambda: 5.)

    def test_wall_timeout_even_when_logical_clock_stalls(self):
        with patch("vision.link.time") as clock:
            clock.monotonic.side_effect = [0., .22]
            clock.sleep.side_effect = AssertionError("still polling after wall deadline")
            with self.assertRaises(TimeoutError):
                self.link.stop()

    def ack(self, sent, token):
        self.link.mode = wire.Mode.TRACK
        self.link.token = 17
        self.link.telemetry_s = 4.95
        self.link.pending[11] = wire.Kind.HEARTBEAT, sent
        payload = wire.ACK.pack(11, wire.Kind.HEARTBEAT, 0, token)
        packet = wire.encode(wire.Kind.ACK, 5, 10, payload)
        self.port.in_waiting = len(packet)
        self.port.read.return_value = packet
        self.link.poll()

    def test_old_ack_cannot_renew_session(self):
        with self.assertRaises(TimeoutError):
            self.ack(4.75, 17)
        self.port.write.assert_not_called()

    def test_other_session_cannot_consume_ack(self):
        with self.assertRaises(RuntimeError):
            self.ack(4.95, 16)
        self.port.write.assert_not_called()

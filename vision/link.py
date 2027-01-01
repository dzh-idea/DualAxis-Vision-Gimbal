"""Pi side of the MCU link. Never opens an F32C bus or retries motion."""
import os
import secrets
import time

from .wire import Kind, Mode, Parser, Sender, decode, finite_number, frame_number, valid_flag


def open_port(name):
    import serial
    if os.name == "posix":
        port = serial.Serial(name, baudrate=115200, timeout=0, write_timeout=.04, exclusive=True)
    else:
        port = serial.Serial(name, baudrate=115200, timeout=0, write_timeout=.04)
    try:
        port.reset_input_buffer()
        return port
    except Exception:
        port.close()
        raise


class Link:
    """Non-blocking reads. Synchronous ACK waits are only used for state changes."""
    def __init__(self, port, log, clock=time.monotonic):
        self.port, self.log, self.clock = port, log, clock
        self.tx, self.rx = Sender(lambda: int(self.clock() * 1000)), Parser()
        self.tx.seq = secrets.randbelow(65536)
        self.pending = {}
        self.mode = None
        self.token = self.last_telemetry = None
        self.heartbeat_s = self.telemetry_s = 0.
        self.finished = False
        self.last_frame = -1

    def _write(self, kind, frame):
        start = self.clock()
        if self.port.write(frame) != len(frame):
            raise OSError("Partial UART write")
        self.pending[self.tx.seq] = kind, start

    def _read(self, wanted=None):
        response = None
        packets = self.rx.feed(self.port.read(min(4096, self.port.in_waiting)))
        now = self.clock()
        # Queued data can arrive after a long pause. Check the old deadlines
        # before a late ACK or a phase-4 sample can replace their evidence.
        if self.mode is not None and now - self.telemetry_s > .24:
            raise TimeoutError("MCU telemetry stale")
        if any(now - sent > .20 for _, sent in self.pending.values()):
            raise TimeoutError("MCU ACK timeout")
        for packet in packets:
            data = decode(packet)
            if packet.kind == Kind.TELEMETRY:
                if not all(finite_number(value) for value in data.values()):
                    raise RuntimeError("Non-finite MCU telemetry")
                if self.mode is not None:
                    if data["fault"] or data["mode"] != self.mode or data["token"] != self.token:
                        self.log("telemetry", dict(received_s=now, **data))
                        raise RuntimeError(f"MCU session stopped or in fault {data['fault']}")
                    if self.last_telemetry is not None:
                        seq, stamp = self.last_telemetry
                        if (not 0 < (packet.seq - seq) % 65536 < 32768 or
                                not 0 < (packet.time_ms - stamp) % 2**32 < 2**31):
                            continue  # stale data cannot refresh the watchdog or finish a run
                    self.last_telemetry = packet.seq, packet.time_ms
                    if self.mode in (Mode.SCAN, Mode.ENDURANCE, Mode.ROTATE) and data["phase"] == 4:
                        self.finished = True
                self.log("telemetry", dict(received_s=now, **data))
                self.telemetry_s = now
            elif packet.kind == Kind.ACK:
                seq = data["seq"]
                sent = self.pending.get(seq)
                if not sent or sent[0] != data["kind"]:
                    continue
                if self.mode is not None and data["token"] != self.token:
                    raise RuntimeError("MCU session changed in ACK")
                del self.pending[seq]
                rtt_ms = (now - sent[1]) * 1000.
                self.log("link", dict(received_s=now, rtt_ms=rtt_ms, half_rtt_ms=rtt_ms/2,
                                      parser_errors=self.rx.errors, **data))
                if data["status"]:
                    raise RuntimeError(f"MCU rejected {sent[0].name}, status={data['status']}")
                if seq == wanted:
                    response = data
        return response

    def _request(self, kind, frame):
        self._write(kind, frame)
        deadline = self.clock() + .20
        wall_limit = time.monotonic() + .20
        while self.clock() < deadline and time.monotonic() < wall_limit:
            reply = self._read(self.tx.seq)
            if reply is not None:
                return reply
            time.sleep(.002)
        raise TimeoutError(f"No {kind.name} ACK")

    def begin(self, name):
        stopped = self.stop()
        if name == "clear":
            self._request(Kind.CLEAR, self.tx.clear())
        elif name not in ("stop", "disarmed"):
            mode = Mode[name.upper()]
            self.token = stopped["token"]
            ack = self._request(Kind.MODE, self.tx.mode(mode, self.token))
            if ack["token"] != self.token:
                raise RuntimeError("Session token changed at startup")
            self.last_telemetry = None
            self.mode = mode
            self.telemetry_s = self.clock()
            self.heartbeat_s = -1.
            self.finished = False
            self.last_frame = -1

    def poll(self):
        self._read()
        now = self.clock()
        if now - self.heartbeat_s >= .08:
            self._write(Kind.HEARTBEAT, self.tx.heartbeat())
            self.heartbeat_s = now

    def target(self, row):
        if self.mode not in (Mode.TRACK, Mode.DRY_RUN):
            return
        frame_id = frame_number(row["frame_id"])
        if frame_id <= self.last_frame:
            return
        if not finite_number(row["capture_s"]):
            raise ValueError("Invalid capture time")
        age = 1000. * (self.clock() - row["capture_s"])
        if not finite_number(age):
            raise ValueError("Invalid target age")
        valid = valid_flag(row["valid"]) and 0 <= age <= 120.
        self._write(Kind.TARGET, self.tx.target(
            frame_id, row["dyaw_deg"], row["dpitch_deg"], valid, max(0, age)))
        self.last_frame = frame_id

    def stop(self):
        self.mode = None
        self.pending.clear()
        return self._request(Kind.STOP, self.tx.stop())

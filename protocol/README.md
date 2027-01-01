# Two serial links

Both ports use 115200 baud, 8N1. The Pi communicates only with the STM32. The STM32 is the sole master of the motor bus. The framing, endianness and checksums differ.

## Raspberry Pi ↔ STM32

The [Python codec](../vision/wire.py) and [C codec](../firmware/core/wire.c) share the following version 1 frame. Multi-byte values are little-endian. The largest frame is 124 bytes.

| Offset | Bytes | Field |
|---:|---:|---|
| 0 | 2 | Sync `A5 5A` |
| 2 | 1 | Version `01` |
| 3 | 1 | Kind 1–7 |
| 4 | 2 | Payload length N, exact for the kind |
| 6 | 2 | Transmitter sequence number, wrapping at 2¹⁶ |
| 8 | 4 | Transmitter monotonic milliseconds, wrapping at 2³² |
| 12 | N | Packed payload |
| 12 + N | 2 | CRC-16/CCITT-FALSE, low byte first |

CRC covers bytes 2 through 11 + N. Use polynomial `0x1021`, initial value `0xFFFF`, no reflection and no final XOR. Struct formats below use Python's `<` prefix. `B`, `H` and `I` denote unsigned 8-, 16- and 32-bit fields. `i` is signed 32-bit and `f` is IEEE 754 binary32.

| Kind | Direction | Format | Fields in order |
|---|---|---|---|
| 1 HEARTBEAT | Pi → MCU | Empty | Nominal 80 ms interval |
| 2 TARGET | Pi → MCU | `IffBH` | Frame ID, yaw right and pitch up in degrees, valid bit, image age in ms |
| 3 MODE | Pi → MCU | `BI` | Requested state, one-use ticket returned by STOP |
| 4 STOP | Pi → MCU | Empty | Cancel motion, open a new session and preserve latched faults |
| 5 CLEAR | Pi → MCU | Empty | Clear a fault after the disable sequence |
| 6 ACK | MCU → Pi | `HBBI` | Acknowledged sequence and kind, status, session token |
| 7 TELEMETRY | MCU → Pi | `BBI6fHHHB12I4fBii` | 110 bytes, also mirrored to the debug port when idle |

ACK status 0 means accepted, 1 invalid content, 2 a timing or sequence violation, and 3 a state or configuration rejection. The acknowledgement reports MCU processing. Check encoder feedback separately for physical arrival.

### Session timing

1. The [Pi client](../vision/link.py) sends STOP first, waits for ACK and returns the ticket in a MODE request within 500 ms. The ticket limits accidental replay and provides no authentication.
2. The [controller](../firmware/core/gimbal.c) accepts forward sequence increments of 1–32767 modulo 65536. It separately rejects duplicate and old image IDs in the 32-bit frame space. A valid STOP bypasses sequence checks. [Overlapping frames](#receiver-boundaries) can still yield a valid command before the STOP.
3. The MCU compares elapsed intervals on each endpoint to estimate added queueing delay, allowing at most one millisecond of drift correction per ten seconds. This budget depends on elapsed time, so increasing the packet rate cannot hide a slowly growing queue. It rejects extra delay or total image age above 120 ms. This estimate cannot identify a constant one-way delay. The Pi logs half the round-trip time as an approximation.
4. The [attitude history](../docs/control.md) associates each accepted correction with its exposure. Reordered captures are rejected even with new packet IDs. Tracking freezes on an invalid observation or after 120 ms without fresh data. The MCU latches a fault after 600 ms without a valid target or 300 ms without a heartbeat. The Pi checks pending ACKs at 200 ms and telemetry age at 240 ms. On failure it attempts STOP.
5. Invalid lengths, versions and CRCs force a search for the next plausible frame. The controller accepts command kinds only. The Pi matches ACKs to outstanding commands and ignores repeated or old telemetry.

### Telemetry payload

| Offset | Format | Fields in order |
|---:|---|---|
| 0 | `BBI` | Mode, fault, session token |
| 6 | `6f` | Joint feedback, unquantized commands and relative IMU angles in degrees. Each pair is yaw then pitch. |
| 30 | `HHHB` | Older IMU age and older encoder age in ms, waypoint index, phase. Age 65535 indicates missing or out-of-range data. |
| 37 | `12I` | IMU samples, control ticks, command pairs, yaw replies, pitch replies, query timeouts, recent jitter in µs, missed samples, reset flags, link errors, IMU skew in µs, sensor errors |
| 85 | `4f` | Body-to-gravity quaternion in w, x, y, z order. Observe the ready flag. |
| 101 | `B` | Bit 0 attitude ready, 1 local singularity, 2 commissioned, 3 tracking |
| 102 | `ii` | Raw yaw and pitch multi-turn encoder readings in 0.1° units |

Relative coordinates use the readings at mode entry. IMU yaw wraps at ±180° and pitch stays within ±90°. Use the encoder fields for joint revolutions. See [mode and fault codes](../docs/control.md).

### Byte-level checks

[Fixed vectors](vectors.json) cover every kind. This TARGET requests −1.25° yaw and +3.5° pitch, with a valid detection aged 17 ms.

```text
A5 5A 01 02 0F 00 FF FF 12 34 56 78 01 00 5A A5 00 00 A0 BF 00 00 60 40 01 11 00 F9 9D
```

Run `python -m unittest tests.test_link.Frames` at the repository root to compare both implementations, split frames at every byte, flip individual bits, and decode a nonzero telemetry fixture produced by the C firmware.

## STM32 ↔ F32C

The [encoder and parser](../firmware/core/f32c.c) use `7A ID CMD DATA... BCC 7B`. The BCC is a bytewise XOR from the header through the last data byte. Payload integers are **big-endian**. ID 1 is yaw and ID 2 is pitch.

| Command | Data | Purpose |
|---|---|---|
| `0E` | `01` | Query total multi-turn angle |
| `06` | None | Enable |
| `00` | `00 03` | Multi-turn direct position mode |
| `01` | Positive 16-bit integer | Speed ceiling in rpm |
| `02` | Signed 32-bit integer | Multi-turn position in 0.1° units |
| `05` | None | Disable |

The yaw query is `7A 01 0E 01 74 7B` and pitch is `7A 02 0E 01 77 7B`. Replies are `7A ID 01 D3 D2 D1 D0 BCC 7B`. The parser checks a nine-byte window before looking for another header. A delimiter inside the payload is valid data.

[The bus scheduler](../firmware/core/bus.c) waits 1.5 s after startup. It permits one outstanding query with a 5.5 ms deadline and a minimum 1 ms quiet interval after transmission or reception, including malformed replies. A valid response must match the pending ID. This protocol lacks sequence numbers, so an extremely late reply can land in a later window for the same ID.

After a commissioned mode starts, the scheduler stages enable, mode, speed and present-position commands for both axes. It then transmits paired setpoints and polls the encoders. STOP discards pending commands and schedules both disables if the bus was active. An active stop also discards encoder validity. Both axes must return fresh readings before the next motion session. Bytes already on the wire cannot be recalled. Verify disable behavior independently on the installed drive revision.

## Receiver boundaries

The MCU checks a rolling 14-byte STOP window independently of the command parser.
This preserves a complete STOP even when an earlier command consumes its first byte
as a valid CRC byte. In an ambiguous overlap both frames may be recognized. A STOP
cannot retract a command already emitted. Keep an independent physical stop available.

The F32C byte codec can decode overlapping prefixes as valid replies. The motor bus
accepts exactly nine bytes for the pending query and waits for 1 ms of silence
before committing a reading. More bytes during that interval discard the candidate.
Freshness is measured from receipt of the last byte. A delayed same-ID reply in a
later query, or an isolated corrupt word with a valid check byte, is indistinguishable
on this protocol. Verify line timing and encoder plausibility on the actual hardware.

The [host regression](../tests/test_frame_safety.c) appends a complete STOP at every
cut of one TARGET frame. It also checks a 13-byte overlapping reply, the 1 ms
boundary across timer rollover and a STOP before a pending reading is committed.
These tests use synthetic byte timestamps. They do not measure UART latency or
the time needed for either motor to stop.

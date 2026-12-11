"""DYP-A01 ultrasonic rangefinder, UART protocol (DYP-A01ANYUB-V2.0).

The sensor streams 4-byte frames at 9600 baud, 8N1:

    0xFF Data_H Data_L SUM

Distance = Data_H * 256 + Data_L, in millimetres. SUM is the low byte of
0xFF + Data_H + Data_L. With RX left open (or high) the sensor sends the
"processed" value, filtered inside the sensor, every 100-300 ms; with RX
held low it sends the raw value every ~100 ms.

0xFF is also a legal data or checksum byte, so a stream can look like it
has a header where it has none. The parser checks the sum and, on a bad
one, moves on by one byte, which finds the real frame boundary again.

The sensor can't measure closer than its blind zone (28 cm) and reaches
7.5 m on a flat hard target, less on grass. Anything outside that, and the
0 it may send when no echo came back, is reported as a reading that is not
valid: the sensor is alive but sees nothing usable.

Kept free of ROS and pyserial so it can be unit-tested anywhere.
"""
from __future__ import annotations

from dataclasses import dataclass

HEADER = 0xFF
FRAME_LEN = 4
BAUD = 9600
MIN_RANGE_M = 0.28    # blind zone
MAX_RANGE_M = 7.5     # datasheet maximum on a flat target; less on grass


@dataclass
class Reading:
    distance_m: float

    @property
    def valid(self) -> bool:
        return MIN_RANGE_M <= self.distance_m <= MAX_RANGE_M


def checksum(data_h: int, data_l: int) -> int:
    return (HEADER + data_h + data_l) & 0xFF


def parse_frame(frame: bytes) -> Reading | None:
    """One 4-byte frame -> Reading, or None if it isn't a valid frame."""
    if len(frame) != FRAME_LEN or frame[0] != HEADER:
        return None
    if checksum(frame[1], frame[2]) != frame[3]:
        return None
    return Reading((frame[1] << 8 | frame[2]) / 1000.0)


class FrameParser:
    """Turns a byte stream into readings. Survives garbage and frames split
    across reads; drops frames with a bad checksum."""

    def __init__(self):
        self.buf = bytearray()
        self.bad_frames = 0

    def feed(self, data: bytes) -> list[Reading]:
        self.buf.extend(data)
        out = []
        while True:
            i = self.buf.find(HEADER)
            if i < 0:
                self.buf.clear()
                return out
            del self.buf[:i]
            if len(self.buf) < FRAME_LEN:
                return out
            r = parse_frame(bytes(self.buf[:FRAME_LEN]))
            if r is None:
                self.bad_frames += 1
                del self.buf[:1]          # not a real header, search again
                continue
            out.append(r)
            del self.buf[:FRAME_LEN]


def fcu_range(reading: Reading) -> float | None:
    """The distance to forward to the flight controller, or None to send
    nothing (ArduPilot then marks the rangefinder as having no data)."""
    return reading.distance_m if reading.valid else None


def make_frame(distance_mm: int) -> bytes:
    """Build a frame (tests and bench tools)."""
    h, l = distance_mm >> 8 & 0xFF, distance_mm & 0xFF
    return bytes((HEADER, h, l, checksum(h, l)))

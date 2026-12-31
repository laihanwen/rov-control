"""AUV telemetry v1 incremental decoder; no serial dependency in this module."""
from dataclasses import dataclass, asdict
import math
import struct

HEADER = b'\xa5\x5a'
FRAME_SIZE = 24


def crc16(data: bytes) -> int:
    crc = 0xffff
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ (0x1021 if crc & 0x8000 else 0)) & 0xffff
    return crc


@dataclass(frozen=True)
class Attitude:
    sequence: int
    sample_ms: int
    pitch_deg: float
    roll_deg: float
    yaw_deg: float

    def to_dict(self):
        return asdict(self)


class Decoder:
    """Feed arbitrary serial chunks. Retains partial frames; resyncs after CRC errors."""
    def __init__(self):
        self.buffer = bytearray()
        self.bad_frames = 0

    def feed(self, data: bytes) -> list[Attitude]:
        self.buffer.extend(data)
        result = []
        while True:
            start = self.buffer.find(HEADER)
            if start < 0:
                self.buffer[:] = b'\xa5' if self.buffer.endswith(b'\xa5') else b''
                break
            del self.buffer[:start]
            if len(self.buffer) < FRAME_SIZE:
                break
            frame = self.buffer[:FRAME_SIZE]
            if (frame[2:4] != b'\x01\x01' or
                    crc16(frame[2:22]) != int.from_bytes(frame[22:24], 'little')):
                self.bad_frames += 1
                del self.buffer[0]
                continue
            values = struct.unpack('<HIfff', frame[4:22])
            del self.buffer[:FRAME_SIZE]
            if not all(math.isfinite(v) for v in values[2:]):
                self.bad_frames += 1
                continue
            result.append(Attitude(*values))
        return result

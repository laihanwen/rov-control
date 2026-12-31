"""Full-duplex serial link driver for Orange Pi 5 Max <-> STM32F405 USART2.

Downlink (Companion -> STM32): fixed 11-byte control frame (0xA5 header, no CRC).
Uplink   (STM32 -> Companion): fixed 24-byte relative Euler-angle frame v1 (CRC-16/CCITT-FALSE).

No pyserial dependency is imported until ``RovSerialLink.open()`` is called, so
command encoding and mock-stream tests work purely with the standard library.
"""

from dataclasses import dataclass
import math
import time
from typing import Callable, Optional

try:
    from .auv_telemetry import Attitude, Decoder
except ImportError:  # pragma: no cover - direct script import
    from auv_telemetry import Attitude, Decoder

CONTROL_FRAME_HEADER = 0xA5
CONTROL_FRAME_SIZE = 11
DEFAULT_PORT = "/dev/ttyUSB0"
DEFAULT_BAUD = 9600


def axis_to_byte(value: float) -> int:
    """Convert normalized axis in [-1.0, 1.0] to protocol byte [0, 255] (center=127)."""
    if not math.isfinite(value):
        raise ValueError(f"axis value must be finite, got {value!r}")
    if value > 1.0:
        value = 1.0
    elif value < -1.0:
        value = -1.0
    if value == 0.0:
        return 127
    if value > 0.0:
        return min(255, 127 + round(value * 128.0))
    return max(0, 127 + round(value * 127.0))


@dataclass(frozen=True)
class ControlCommand:
    yaw: float = 0.0
    surge: float = 0.0
    heave: float = 0.0
    sway: float = 0.0
    servo_dial: int = 127
    speed_gear: int = 0
    servo_select: int = 0
    pitch_enable: bool = False
    yaw_pid: bool = False
    pitch_increase: bool = False


def neutral_command(**overrides) -> ControlCommand:
    """Return a safe neutral command with optional field overrides."""
    return ControlCommand(**overrides)


def encode_command(cmd: ControlCommand) -> bytes:
    """Encode a ControlCommand into the 11-byte STM32 downlink frame."""
    if cmd.speed_gear not in (0, 1, 2):
        raise ValueError(f"speed_gear must be 0 (slow), 1 (mid), or 2 (fast), got {cmd.speed_gear!r}")
    servo_dial = max(0, min(255, int(cmd.servo_dial)))
    servo_select = max(0, min(255, int(cmd.servo_select)))
    return bytes((
        CONTROL_FRAME_HEADER,
        axis_to_byte(cmd.yaw),
        axis_to_byte(cmd.surge),
        axis_to_byte(cmd.heave),
        axis_to_byte(cmd.sway),
        servo_dial,
        cmd.speed_gear,
        servo_select,
        1 if cmd.pitch_enable else 0,
        1 if cmd.yaw_pid else 0,
        1 if cmd.pitch_increase else 0,
    ))


class RovSerialLink:
    """Full-duplex controller/telemetry link sharing one UART device."""

    def __init__(
        self,
        port: str = DEFAULT_PORT,
        baud: int = DEFAULT_BAUD,
        *,
        serial_obj=None,
        clock: Callable[[], float] = time.monotonic,
    ):
        self.port = port
        self.baud = baud
        self._serial = serial_obj
        self._owns_serial = serial_obj is None
        self._clock = clock
        self.decoder = Decoder()
        self.latest_attitude: Optional[Attitude] = None
        self.last_rx_time: Optional[float] = None

    def open(self) -> "RovSerialLink":
        if self._serial is None:
            import serial
            self._serial = serial.Serial(
                self.port,
                self.baud,
                timeout=0,
                bytesize=8,
                parity="N",
                stopbits=1,
                xonxoff=False,
                rtscts=False,
                dsrdtr=False,
                exclusive=True,
            )
            self._owns_serial = True
        return self

    def close(self) -> None:
        if self._serial is not None and self._owns_serial:
            self._serial.close()
            self._serial = None

    def __enter__(self) -> "RovSerialLink":
        return self.open()

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def send_command(self, cmd: ControlCommand) -> bytes:
        if self._serial is None:
            raise RuntimeError("RovSerialLink is not open")
        frame = encode_command(cmd)
        self._serial.write(frame)
        return frame

    def send_neutral(self) -> bytes:
        return self.send_command(neutral_command())

    def poll_attitude(self, read_size: int = 256) -> list[Attitude]:
        if self._serial is None:
            raise RuntimeError("RovSerialLink is not open")
        data = self._serial.read(read_size)
        if not data:
            return []
        frames = self.decoder.feed(data)
        if frames:
            self.latest_attitude = frames[-1]
            self.last_rx_time = self._clock()
        return frames

    def is_telemetry_stale(self, max_age_s: float = 1.0) -> bool:
        if self.last_rx_time is None:
            return True
        return (self._clock() - self.last_rx_time) > max_age_s

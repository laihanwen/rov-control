"""Orange Pi 5 Max companion package for rov-control."""

from .auv_telemetry import Attitude, Decoder, crc16
from .rov_link import (
    CONTROL_FRAME_HEADER,
    CONTROL_FRAME_SIZE,
    DEFAULT_BAUD,
    DEFAULT_PORT,
    ControlCommand,
    RovSerialLink,
    axis_to_byte,
    encode_command,
    neutral_command,
)

__all__ = [
    "Attitude",
    "CONTROL_FRAME_HEADER",
    "CONTROL_FRAME_SIZE",
    "ControlCommand",
    "DEFAULT_BAUD",
    "DEFAULT_PORT",
    "Decoder",
    "RovSerialLink",
    "axis_to_byte",
    "crc16",
    "encode_command",
    "neutral_command",
]

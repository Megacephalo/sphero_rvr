"""Builders for the RVR commands needed by the characterisation procedures."""

from dataclasses import dataclass
import math
import struct
from typing import Iterable, Optional

from .protocol import Flag, pack_float, Packet

NORDIC = 0x01
ST = 0x02

POWER, DRIVE, SENSOR = 0x13, 0x16, 0x18
WAKE, SLEEP = 0x0D, 0x01
TANK_SI, COMMAND_TIMEOUT = 0x32, 0x22
CONFIGURE_STREAM, START_STREAM, STOP_STREAM, CLEAR_STREAM = 0x39, 0x3A, 0x3B, 0x3C
STREAM_DATA_NOTIFY = 0x3D
MIN_STREAM_PERIOD_MS = 33


@dataclass(frozen=True)
class Addressing:
    """Target and source bytes; the robot's preferred values are confirmed on hardware."""

    nordic: int = NORDIC
    st: int = ST
    source: Optional[int] = None


DEFAULT = Addressing()


def _command(did, cid, seq, target, addr: Addressing, payload=b'') -> Packet:
    flags = Flag.REQUESTS_RESPONSE | Flag.IS_ACTIVITY | Flag.HAS_TARGET
    if addr.source is not None:
        flags |= Flag.HAS_SOURCE
    return Packet(flags=int(flags), target=target, source=addr.source,
                  did=did, cid=cid, seq=seq & 0xFF, payload=bytes(payload))


def wake(seq: int, addr: Addressing = DEFAULT) -> Packet:
    return _command(POWER, WAKE, seq, addr.nordic, addr)


def _clamp(value: float, limit: float) -> float:
    if not math.isfinite(value):
        return 0.0
    return max(-limit, min(limit, value))


def drive_tank_si(left: float, right: float, seq: int, max_speed: float = 1.5,
                  addr: Addressing = DEFAULT) -> Packet:
    payload = pack_float(_clamp(left, max_speed)) + pack_float(_clamp(right, max_speed))
    return _command(DRIVE, TANK_SI, seq, addr.st, addr, payload)


def set_command_timeout(timeout_ms: int, seq: int, addr: Addressing = DEFAULT) -> Packet:
    return _command(DRIVE, COMMAND_TIMEOUT, seq, addr.st, addr, struct.pack('>H', timeout_ms))


def configure_streaming(token: int, services: Iterable, seq: int,
                        addr: Addressing = DEFAULT) -> Packet:
    payload = bytes([token]) + b''.join(
        struct.pack('>HB', s.service_id, s.data_size) for s in services)
    return _command(SENSOR, CONFIGURE_STREAM, seq, addr.st, addr, payload)


def start_streaming(period_ms: int, seq: int, addr: Addressing = DEFAULT) -> Packet:
    if period_ms < MIN_STREAM_PERIOD_MS:
        raise ValueError(f'stream period must be >= {MIN_STREAM_PERIOD_MS} ms')
    return _command(SENSOR, START_STREAM, seq, addr.st, addr, struct.pack('>H', period_ms))


def stop_streaming(seq: int, addr: Addressing = DEFAULT) -> Packet:
    return _command(SENSOR, STOP_STREAM, seq, addr.st, addr)


def clear_streaming(seq: int, addr: Addressing = DEFAULT) -> Packet:
    return _command(SENSOR, CLEAR_STREAM, seq, addr.st, addr)

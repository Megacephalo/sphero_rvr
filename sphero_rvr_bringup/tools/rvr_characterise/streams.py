"""Decoding of streaming-service notifications (Encoders and CoreTime)."""

from dataclasses import dataclass
import struct
from typing import Dict, List, Optional, Tuple

from .protocol import Packet

THIRTY_TWO_BIT = 0x02


@dataclass(frozen=True)
class Service:
    """A streaming service: id, field names and field size code."""

    name: str
    service_id: int
    fields: Tuple[str, ...]
    data_size: int = THIRTY_TWO_BIT
    ranges: Optional[Tuple[Tuple[float, float], ...]] = None

    @property
    def byte_count(self) -> int:
        return 4 * len(self.fields)


ENCODERS = Service('Encoders', 0x000B, ('left', 'right'))
CORE_TIME = Service('CoreTime', 0x0009, ('upper', 'lower'))
IMU = Service('IMU', 0x0001, ('pitch', 'roll', 'yaw'),
              ranges=((-180.0, 180.0), (-90.0, 90.0), (-180.0, 180.0)))
LOCATOR = Service('Locator', 0x0006, ('x', 'y'), ranges=((-16000.0, 16000.0),) * 2)


class Layout:
    """Maps stream tokens to the ordered services configured in each slot."""

    def __init__(self, slots: Dict[int, List[Service]]):
        self._slots = slots

    def decode(self, pkt: Packet) -> Optional[dict]:
        if not pkt.payload or pkt.payload[0] not in self._slots:
            return None
        services = self._slots[pkt.payload[0]]
        data = pkt.payload[1:]
        if len(data) < sum(s.byte_count for s in services):
            return None
        out, i = {}, 0
        for svc in services:
            raw = struct.unpack_from('>' + 'I' * len(svc.fields), data, i)
            i += svc.byte_count
            out[svc.name] = _interpret(svc, raw)
        return out


def _interpret(svc: Service, raw) -> dict:
    if svc is CORE_TIME:
        return {'ms': (raw[0] << 32) | raw[1]}
    if svc.ranges:
        return {name: lo + (v / 0xFFFFFFFF) * (hi - lo)
                for name, v, (lo, hi) in zip(svc.fields, raw, svc.ranges)}
    # Encoders: raw tick counters, two's-complement int32, no scaling.
    return {name: _to_int32(v) for name, v in zip(svc.fields, raw)}


def _to_int32(value: int) -> int:
    return value - (1 << 32) if value & 0x80000000 else value


def tick_delta(old: int, new: int) -> int:
    """Signed difference between two int32 tick counters, safe across wrap-around."""
    return _to_int32((new - old) & 0xFFFFFFFF)

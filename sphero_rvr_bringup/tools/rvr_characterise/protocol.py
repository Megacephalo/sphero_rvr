"""Sphero API v2 packet framing: escaping, checksum, encoding and incremental decoding."""

from dataclasses import dataclass
import enum
import struct
from typing import List, Optional

SOP = 0x8D
EOP = 0xD8
ESC = 0xAB
_ESCAPED = {SOP: 0x05, EOP: 0x50, ESC: 0x23}
_UNESCAPED = {v: k for k, v in _ESCAPED.items()}

ERROR_NAMES = {
    0x00: 'success', 0x01: 'bad_did', 0x02: 'bad_cid', 0x03: 'not_yet_implemented',
    0x04: 'restricted', 0x05: 'bad_data_length', 0x06: 'failed', 0x07: 'bad_data_value',
    0x08: 'busy', 0x09: 'bad_tid', 0x0A: 'target_unavailable',
}


class Flag(enum.IntFlag):
    """Header flag bits."""

    IS_RESPONSE = 0x01
    REQUESTS_RESPONSE = 0x02
    REQUESTS_RESPONSE_IF_ERROR = 0x04
    IS_ACTIVITY = 0x08
    HAS_TARGET = 0x10
    HAS_SOURCE = 0x20
    HAS_MORE_FLAGS = 0x80


class FramingError(ValueError):
    """Raised for an invalid escape sequence."""


@dataclass(frozen=True)
class Packet:
    """A decoded Sphero API packet."""

    flags: int
    did: int
    cid: int
    seq: int
    target: Optional[int] = None
    source: Optional[int] = None
    error: Optional[int] = None
    payload: bytes = b''

    @property
    def is_response(self) -> bool:
        return bool(self.flags & Flag.IS_RESPONSE)


def checksum(body: bytes) -> int:
    """Return the checksum byte for an unescaped packet body."""
    return ~sum(body) & 0xFF


def escape(data: bytes) -> bytes:
    out = bytearray()
    for b in data:
        if b in _ESCAPED:
            out += bytes([ESC, _ESCAPED[b]])
        else:
            out.append(b)
    return bytes(out)


def unescape(data: bytes) -> bytes:
    out = bytearray()
    it = iter(data)
    for b in it:
        if b == ESC:
            nxt = next(it, None)
            if nxt not in _UNESCAPED:
                raise FramingError(f'invalid escape sequence AB {nxt!r}')
            out.append(_UNESCAPED[nxt])
        else:
            out.append(b)
    return bytes(out)


def _body(pkt: Packet) -> bytes:
    body = bytearray([pkt.flags & 0xFF])
    if pkt.flags & Flag.HAS_TARGET:
        body.append(pkt.target)
    if pkt.flags & Flag.HAS_SOURCE:
        body.append(pkt.source)
    body += bytes([pkt.did, pkt.cid, pkt.seq & 0xFF])
    if pkt.flags & Flag.IS_RESPONSE:
        body.append(pkt.error or 0)
    body += pkt.payload
    return bytes(body)


def encode(pkt: Packet) -> bytes:
    """Encode a packet into a framed, escaped byte string."""
    body = _body(pkt)
    return bytes([SOP]) + escape(body + bytes([checksum(body)])) + bytes([EOP])


class HeaderError(ValueError):
    """Raised when a packet header cannot be parsed."""


def parse_body(body: bytes) -> Packet:
    """Parse an unescaped, checksum-validated body (including the trailing checksum byte)."""
    data = body[:-1]
    flags = data[0]
    if flags & Flag.HAS_MORE_FLAGS:
        raise HeaderError('extended flags are not supported')
    i = 1
    target = source = error = None
    if flags & Flag.HAS_TARGET:
        target = data[i]
        i += 1
    if flags & Flag.HAS_SOURCE:
        source = data[i]
        i += 1
    if len(data) < i + 3:
        raise HeaderError('truncated header')
    did, cid, seq = data[i], data[i + 1], data[i + 2]
    i += 3
    if flags & Flag.IS_RESPONSE:
        if len(data) <= i:
            raise HeaderError('missing error code')
        error = data[i]
        i += 1
    return Packet(flags=flags, target=target, source=source, did=did, cid=cid, seq=seq,
                  error=error, payload=bytes(data[i:]))


class FrameDecoder:
    """Incremental decoder that resynchronises on the next SOP after any error."""

    def __init__(self, max_frame_length: int = 512):
        self._max = max_frame_length
        self._buf: Optional[bytearray] = None
        self.checksum_errors = 0
        self.framing_errors = 0
        self.header_errors = 0

    def feed(self, data: bytes) -> List[Packet]:
        packets = []
        for b in data:
            if b == SOP:
                if self._buf is not None:
                    self.framing_errors += 1
                self._buf = bytearray()
            elif self._buf is None:
                continue
            elif b == EOP:
                pkt = self._finish(bytes(self._buf))
                self._buf = None
                if pkt is not None:
                    packets.append(pkt)
            else:
                self._buf.append(b)
                if len(self._buf) > self._max:
                    self.framing_errors += 1
                    self._buf = None
        return packets

    def _finish(self, raw: bytes) -> Optional[Packet]:
        try:
            body = unescape(raw)
        except FramingError:
            self.framing_errors += 1
            return None
        if len(body) < 5:
            self.framing_errors += 1
            return None
        if sum(body) & 0xFF != 0xFF:
            self.checksum_errors += 1
            return None
        try:
            return parse_body(body)
        except HeaderError:
            self.header_errors += 1
            return None


def error_name(code: int) -> str:
    return ERROR_NAMES.get(code, f'unknown(0x{code:02x})')


def pack_float(value: float) -> bytes:
    return struct.pack('>f', value)


def unpack_float(data: bytes) -> float:
    return struct.unpack('>f', data)[0]

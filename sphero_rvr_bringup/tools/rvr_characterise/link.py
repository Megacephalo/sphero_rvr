"""Synchronous request/response link over a byte port (pyserial or a test double)."""

import time
from typing import Callable, Optional

from .protocol import encode, FrameDecoder, Packet


class RequestTimeout(TimeoutError):
    """No response arrived for a request within its timeout."""


class Link:
    """Sends commands, matches responses by (did, cid, seq) and dispatches notifications."""

    def __init__(self, port, clock: Callable[[], float] = time.monotonic,
                 on_notification: Optional[Callable[[Packet], None]] = None, tap=None):
        self._port = port
        self._clock = clock
        self.on_notification = on_notification or (lambda pkt: None)
        self._tap = tap
        self._decoder = FrameDecoder()
        self._seq = 0

    @property
    def decoder(self) -> FrameDecoder:
        return self._decoder

    def _record(self, direction: str, data: bytes):
        if self._tap is not None and data:
            self._tap.write(f'{self._clock():.6f} {direction} {data.hex().upper()}\n'.encode())

    def send(self, build: Callable[[int], Packet]) -> Packet:
        pkt = build(self._seq)
        self._seq = (self._seq + 1) & 0xFF
        frame = encode(pkt)
        self._record('TX', frame)
        self._port.write(frame)
        return pkt

    def poll(self, size: int = 256):
        """Read available bytes; dispatch notifications; return responses received."""
        data = self._port.read(size)
        self._record('RX', data)
        responses = []
        for pkt in self._decoder.feed(data):
            if pkt.is_response:
                responses.append(pkt)
            else:
                self.on_notification(pkt)
        return responses

    def request(self, build: Callable[[int], Packet], timeout: float = 0.5) -> Packet:
        req = self.send(build)
        deadline = self._clock() + timeout
        while self._clock() < deadline:
            for resp in self.poll():
                if (resp.did, resp.cid, resp.seq) == (req.did, req.cid, req.seq):
                    return resp
        raise RequestTimeout(f'no response to DID 0x{req.did:02x} CID 0x{req.cid:02x}')

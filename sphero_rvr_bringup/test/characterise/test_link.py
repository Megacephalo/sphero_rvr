"""Tests for the serial link: request/response matching, notifications and byte tap."""

import io

import pytest

from rvr_characterise import commands as c
from rvr_characterise import protocol as p
from rvr_characterise.link import Link, RequestTimeout


class FakePort:
    """In-memory serial port that answers every request with a configurable error code."""

    def __init__(self, error=0x00, answer=True, extra=b''):
        self.written = bytearray()
        self._rx = bytearray(extra)
        self._error = error
        self._answer = answer

    def write(self, data):
        self.written += data
        if self._answer:
            for req in p.FrameDecoder().feed(data):
                resp = p.Packet(flags=p.Flag.IS_RESPONSE | p.Flag.HAS_TARGET, target=0x01,
                                did=req.did, cid=req.cid, seq=req.seq, error=self._error)
                self._rx += p.encode(resp)
        return len(data)

    def read(self, size=1):
        out, self._rx = bytes(self._rx[:size]), self._rx[size:]
        return out


class FakeClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        self.t += 0.01
        return self.t


def test_request_returns_matching_response():
    link = Link(FakePort(), clock=FakeClock())
    resp = link.request(lambda seq: c.wake(seq))
    assert resp.did == 0x13 and resp.cid == 0x0D and resp.error == 0


def test_device_error_is_reported():
    link = Link(FakePort(error=0x07), clock=FakeClock())
    resp = link.request(lambda seq: c.wake(seq))
    assert p.error_name(resp.error) == 'bad_data_value'


def test_missing_response_times_out():
    link = Link(FakePort(answer=False), clock=FakeClock())
    with pytest.raises(RequestTimeout):
        link.request(lambda seq: c.wake(seq), timeout=0.2)


def test_sequence_numbers_increment_and_wrap():
    link = Link(FakePort(), clock=FakeClock())
    seqs = [link.request(lambda seq: c.wake(seq)).seq for _ in range(258)]
    assert seqs[:2] == [0, 1] and seqs[255] == 255 and seqs[256] == 0


def test_notifications_are_dispatched_not_treated_as_responses():
    note = p.Packet(flags=p.Flag.HAS_TARGET, target=0x01, did=0x18, cid=0x3D, seq=0,
                    payload=b'\x02')
    port = FakePort(extra=p.encode(note))
    seen = []
    link = Link(port, clock=FakeClock(), on_notification=seen.append)
    link.request(lambda seq: c.wake(seq))
    assert seen == [note]


def test_tap_records_both_directions_with_timestamps():
    tap = io.BytesIO()
    link = Link(FakePort(), clock=FakeClock(), tap=tap)
    link.request(lambda seq: c.wake(seq))
    lines = tap.getvalue().decode().splitlines()
    assert lines[0].split()[1] == 'TX' and lines[0].split()[2] == '8D1A01130D00C4D8'
    assert any(line.split()[1] == 'RX' for line in lines)

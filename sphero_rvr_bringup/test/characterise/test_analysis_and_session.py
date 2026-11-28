"""Tests for calibration maths and the recording session against a simulated robot."""

import csv
import math
import struct

import pytest

from rvr_characterise import analysis
from rvr_characterise import protocol as p
from rvr_characterise.link import Link
from rvr_characterise.session import Session


def test_ticks_per_metre_uses_mean_of_both_tracks_against_reference_distance():
    assert analysis.ticks_per_metre(1000, 1100, 0.5) == pytest.approx(2100.0)


def test_ticks_per_revolution_from_ticks_per_metre():
    expected = 1000 * 2 * math.pi * 0.033
    assert analysis.ticks_per_revolution(1000.0, 0.033) == pytest.approx(expected)


def test_effective_separation_from_differential_travel_and_yaw():
    # Left back 0.3 m, right forward 0.3 m, robot turned +2*pi rad.
    expected = 0.6 / (2 * math.pi)
    assert analysis.effective_separation(-0.3, 0.3, 2 * math.pi) == pytest.approx(expected)


def test_yaw_unwrap_accumulates_across_the_180_degree_boundary():
    assert analysis.unwrap_degrees([170.0, -170.0, -10.0, 170.0])[-1] == pytest.approx(530.0)


def _notify(token, words):
    payload = bytes([token]) + b''.join(struct.pack('>I', w & 0xFFFFFFFF) for w in words)
    return p.encode(p.Packet(flags=p.Flag.HAS_TARGET, target=0x01, did=0x18, cid=0x3D, seq=0,
                             payload=payload))


class FakeRobot:
    """Answers every request with success; once streaming starts, emits encoder samples."""

    def __init__(self, samples=5):
        self.requests = []
        self._rx = bytearray()
        self._streaming = False
        self._left = 0
        self._remaining = samples
        self._slots = {}

    def write(self, data):
        for req in p.FrameDecoder().feed(data):
            self.requests.append((req.did, req.cid, req.payload))
            if (req.did, req.cid) == (0x18, 0x39):
                ids = [int.from_bytes(req.payload[i:i + 2], 'big')
                       for i in range(1, len(req.payload), 3)]
                self._slots[req.payload[0]] = ids
            if (req.did, req.cid) == (0x18, 0x3A):
                self._streaming = True
            self._rx += p.encode(p.Packet(flags=p.Flag.IS_RESPONSE, did=req.did, cid=req.cid,
                                          seq=req.seq, error=0))
        return len(data)

    def read(self, size=1):
        if self._streaming and self._remaining and not self._rx:
            self._remaining -= 1
            self._left += 10
            words = {0x0001: [0x7FFFFFFF] * 3, 0x0006: [0x7FFFFFFF] * 2,
                     0x000B: [self._left, -self._left], 0x0009: [0, 1000 + 33 * self._left // 10]}
            for token in sorted(self._slots, reverse=True):
                self._rx += _notify(token, [w for sid in self._slots[token] for w in words[sid]])
        out, self._rx = bytes(self._rx[:size]), self._rx[size:]
        return out


class StepClock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        self.t += 0.001
        return self.t


def test_record_session_configures_streams_and_writes_samples(tmp_path):
    robot = FakeRobot(samples=5)
    session = Session(Link(robot, clock=StepClock()), clock=robot_clock_free())
    out = tmp_path / 'rec.csv'
    summary = session.record(duration=0.5, period_ms=33, csv_path=out)
    cids = [(did, cid) for did, cid, _ in robot.requests]
    assert (0x13, 0x0D) in cids                       # wake
    assert (0x18, 0x39) in cids and (0x18, 0x3A) in cids  # configure + start
    configured_tokens = {payload[0] for did, cid, payload in robot.requests
                         if (did, cid) == (0x18, 0x39)}
    assert configured_tokens == {1, 2}  # CoreTime (slot 3) is constant zero on this firmware
    assert cids[-2:] == [(0x18, 0x3B), (0x18, 0x3C)]  # stop + clear
    rows = list(csv.DictReader(out.open()))
    assert [int(r['left']) for r in rows] == [10, 20, 30, 40, 50]
    assert [int(r['right']) for r in rows] == [-10, -20, -30, -40, -50]
    assert 'core_time_ms' not in rows[0]
    assert summary['samples'] == 5


def robot_clock_free():
    return StepClock()

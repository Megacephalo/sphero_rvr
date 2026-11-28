"""Every golden frame captured from the robot must decode and re-encode byte-exactly."""

import pathlib

import pytest

from rvr_characterise import protocol as p

FIXTURE = (pathlib.Path(__file__).resolve().parents[3]
           / 'sphero_rvr_core' / 'test' / 'fixtures' / 'rvr_frames.txt')


def _frames():
    for line in FIXTURE.read_text().splitlines():
        if line and not line.startswith('#'):
            direction, name, hexdata = line.split()
            yield pytest.param(bytes.fromhex(hexdata), id=f'{direction}-{name}')


@pytest.mark.parametrize('frame', list(_frames()))
def test_golden_frame_round_trips(frame):
    decoder = p.FrameDecoder()
    packets = decoder.feed(frame)
    assert len(packets) == 1 and decoder.checksum_errors == 0
    assert p.encode(packets[0]) == frame

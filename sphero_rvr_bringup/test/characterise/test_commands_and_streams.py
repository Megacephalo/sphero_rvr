"""Tests for command builders, stream decoding, statistics and SDK independence."""

import ast
import csv
import math
import pathlib

import pytest

from rvr_characterise import commands as c
from rvr_characterise import protocol as p
from rvr_characterise import recorder, stats, streams

TOOL_DIR = pathlib.Path(__file__).resolve().parents[2] / 'tools' / 'rvr_characterise'


def test_wake_is_addressed_to_nordic_power_device():
    pkt = c.wake(seq=5)
    assert (pkt.target, pkt.did, pkt.cid, pkt.seq) == (c.NORDIC, 0x13, 0x0D, 5)
    assert pkt.flags & p.Flag.REQUESTS_RESPONSE and pkt.flags & p.Flag.IS_ACTIVITY


def test_targets_and_source_are_configurable():
    addr = c.Addressing(nordic=0x11, st=0x12, source=0x01)
    pkt = c.drive_tank_si(0.0, 0.0, seq=1, addr=addr)
    assert pkt.target == 0x12 and pkt.source == 0x01 and pkt.flags & p.Flag.HAS_SOURCE


def test_tank_drive_payload_is_two_big_endian_floats_to_st():
    pkt = c.drive_tank_si(0.5, -0.25, seq=1)
    assert (pkt.target, pkt.did, pkt.cid) == (c.ST, 0x16, 0x32)
    assert pkt.payload == bytes.fromhex('3F000000BE800000')


def test_tank_drive_clamps_and_neutralises_nan():
    assert c.drive_tank_si(3.0, -3.0, seq=1, max_speed=1.5).payload == (
        p.pack_float(1.5) + p.pack_float(-1.5))
    assert c.drive_tank_si(math.nan, 0.2, seq=1).payload[:4] == p.pack_float(0.0)


def test_command_timeout_payload_is_uint16_milliseconds():
    pkt = c.set_command_timeout(250, seq=1)
    assert (pkt.did, pkt.cid, pkt.payload) == (0x16, 0x22, bytes.fromhex('00FA'))


def test_streaming_configuration_lists_service_triples():
    pkt = c.configure_streaming(token=2, services=[streams.ENCODERS], seq=1)
    assert (pkt.target, pkt.did, pkt.cid) == (c.ST, 0x18, 0x39)
    assert pkt.payload == bytes.fromhex('02000B02')


def test_start_streaming_rejects_period_below_33_ms():
    assert c.start_streaming(33, seq=1).payload == bytes.fromhex('0021')
    with pytest.raises(ValueError):
        c.start_streaming(20, seq=1)


def test_encoder_notification_decodes_raw_signed_ticks():
    layout = streams.Layout({2: [streams.ENCODERS]})
    pkt = p.Packet(flags=p.Flag.HAS_TARGET, target=0x01, did=0x18, cid=0x3D, seq=0,
                   payload=bytes.fromhex('02000003E8FFFFFF9C'))
    sample = layout.decode(pkt)
    assert sample == {'Encoders': {'left': 1000, 'right': -100}}


def test_truncated_notification_returns_none():
    layout = streams.Layout({2: [streams.ENCODERS]})
    pkt = p.Packet(flags=0, did=0x18, cid=0x3D, seq=0, payload=bytes.fromhex('02000003'))
    assert layout.decode(pkt) is None


def test_core_time_is_reconstructed_from_two_words():
    layout = streams.Layout({3: [streams.CORE_TIME]})
    pkt = p.Packet(flags=0, did=0x18, cid=0x3D, seq=0, payload=bytes.fromhex('030000000100000010'))
    assert layout.decode(pkt) == {'CoreTime': {'ms': 4294967312}}


@pytest.mark.parametrize('old,new,delta', [
    (2147483600, -2147483596, 100),
    (-2147483596, 2147483600, -100),
    (10, 7, -3),
])
def test_tick_delta_is_wrap_safe(old, new, delta):
    assert streams.tick_delta(old, new) == delta


def test_interval_statistics():
    result = stats.intervals([0.000, 0.033, 0.066, 0.100, 0.133])
    assert result['count'] == 4
    assert result['p50'] == pytest.approx(0.033)
    assert result['max'] == pytest.approx(0.034)


def test_recorder_writes_header_and_rows(tmp_path):
    out = tmp_path / 'log.csv'
    with recorder.CsvRecorder(out) as rec:
        rec.write(host_time=1.5, core_time_ms=1000, left=10, right=-3, decode_errors=0)
    rows = list(csv.DictReader(out.open()))
    assert rows == [{'host_time': '1.5', 'core_time_ms': '1000', 'left': '10',
                     'right': '-3', 'decode_errors': '0'}]


def test_tool_never_imports_the_sphero_sdk():
    for source in TOOL_DIR.glob('*.py'):
        tree = ast.parse(source.read_text())
        for node in ast.walk(tree):
            names = []
            if isinstance(node, ast.Import):
                names = [a.name for a in node.names]
            elif isinstance(node, ast.ImportFrom):
                names = [node.module or '']
            assert not any(n.split('.')[0] == 'sphero_sdk' for n in names), source.name


def test_scaled_attribute_maps_full_scale_to_range():
    layout = streams.Layout({1: [streams.IMU]})
    pkt = p.Packet(flags=0, did=0x18, cid=0x3D, seq=0,
                   payload=bytes([1]) + bytes.fromhex('00000000' 'FFFFFFFF' '7FFFFFFF'))
    imu = layout.decode(pkt)['IMU']
    assert imu['pitch'] == pytest.approx(-180.0)
    assert imu['roll'] == pytest.approx(90.0)
    assert imu['yaw'] == pytest.approx(0.0, abs=1e-4)


def test_locator_and_encoders_share_a_slot_in_configured_order():
    layout = streams.Layout({2: [streams.LOCATOR, streams.ENCODERS]})
    payload = bytes([2]) + bytes.fromhex('FFFFFFFF' '7FFFFFFF' '00000001' '00000002')
    sample = layout.decode(p.Packet(flags=0, did=0x18, cid=0x3D, seq=0, payload=payload))
    assert sample['Locator']['x'] == pytest.approx(16000.0)
    assert sample['Locator']['y'] == pytest.approx(0.0, abs=1e-2)
    assert sample['Encoders'] == {'left': 1, 'right': 2}

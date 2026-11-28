"""Tests for the standalone Sphero API v2 framing used by the characterisation tool."""

import random

import pytest

from rvr_characterise import protocol as p


def wake_packet(seq=0x05):
    return p.Packet(flags=p.Flag.REQUESTS_RESPONSE | p.Flag.IS_ACTIVITY | p.Flag.HAS_TARGET,
                    target=0x01, did=0x13, cid=0x0D, seq=seq)


def test_command_with_target_and_no_payload_is_framed_exactly():
    assert p.encode(wake_packet()) == bytes.fromhex('8D1A01130D05BFD8')


def test_checksum_is_complement_of_low_byte_of_sum():
    assert p.checksum(bytes([0x1A, 0x01, 0x13, 0x0D, 0x05])) == 0xBF


def test_reserved_bytes_in_payload_are_escaped():
    pkt = p.Packet(flags=p.Flag.HAS_TARGET, target=0x02, did=0x16, cid=0x32, seq=1,
                   payload=bytes([0x8D, 0xD8, 0xAB]))
    body = p.encode(pkt)[1:-1]
    assert 0x8D not in body and 0xD8 not in body
    assert bytes.fromhex('AB05AB50AB23') in body


def test_escape_round_trip_covers_every_byte_value():
    data = bytes(range(256))
    assert p.unescape(p.escape(data)) == data


def test_invalid_escape_sequence_is_a_framing_error():
    with pytest.raises(p.FramingError):
        p.unescape(bytes([0xAB, 0x7F]))


def test_decode_round_trip_preserves_all_fields():
    pkt = p.Packet(flags=p.Flag.IS_RESPONSE | p.Flag.HAS_TARGET | p.Flag.HAS_SOURCE,
                   target=0x01, source=0x12, did=0x18, cid=0x3D, seq=0x00, error=0x00,
                   payload=bytes([0x02, 0x00, 0x00, 0x03, 0xE8]))
    decoder = p.FrameDecoder()
    assert decoder.feed(p.encode(pkt)) == [pkt]


def test_packet_split_across_reads_is_emitted_once_after_eop():
    decoder = p.FrameDecoder()
    frame = p.encode(wake_packet())
    out = []
    for i, b in enumerate(frame):
        got = decoder.feed(bytes([b]))
        if i < len(frame) - 1:
            assert got == []
        out += got
    assert out == [wake_packet()]


def test_several_packets_in_one_read_are_emitted_in_order():
    pkts = [wake_packet(seq=s) for s in (1, 2, 3)]
    assert p.FrameDecoder().feed(b''.join(p.encode(x) for x in pkts)) == pkts


def test_garbage_and_bad_checksum_are_skipped():
    bad = bytearray(p.encode(wake_packet(seq=9)))
    bad[3] ^= 0x01
    decoder = p.FrameDecoder()
    out = decoder.feed(bytes([0x00, 0x42, 0x13]) + bytes(bad) + p.encode(wake_packet(seq=10)))
    assert out == [wake_packet(seq=10)]
    assert decoder.checksum_errors == 1


def test_oversized_frame_is_discarded_and_decoding_resumes():
    decoder = p.FrameDecoder(max_frame_length=16)
    out = decoder.feed(bytes([0x8D]) + bytes([0x01] * 40) + p.encode(wake_packet()))
    assert out == [wake_packet()]
    assert decoder.framing_errors == 1


def test_extended_flags_are_rejected():
    body = bytes([0x80 | 0x08, 0x13, 0x0D, 0x01])
    frame = bytes([0x8D]) + p.escape(body + bytes([p.checksum(body)])) + bytes([0xD8])
    decoder = p.FrameDecoder()
    assert decoder.feed(frame) == []
    assert decoder.header_errors == 1


def test_response_error_code_is_named_and_unknown_is_preserved():
    assert p.error_name(0x07) == 'bad_data_value'
    assert p.error_name(0x42) == 'unknown(0x42)'


def test_float_packing_is_big_endian_ieee754():
    assert p.pack_float(-0.25) == bytes.fromhex('BE800000')
    assert p.unpack_float(bytes.fromhex('BE800000')) == -0.25


def test_fuzzed_streams_never_raise():
    rng = random.Random(1234)
    decoder = p.FrameDecoder()
    for _ in range(200):
        decoder.feed(bytes(rng.randrange(256) for _ in range(rng.randrange(1, 64))))

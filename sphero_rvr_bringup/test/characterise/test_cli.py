"""Tests for drive profiles and command-line parsing."""

import pytest

from rvr_characterise import cli


def test_straight_profile_drives_then_stops():
    prof = cli.straight(speed=0.2, seconds=2.0)
    assert prof(0.5) == (0.2, 0.2)
    assert prof(2.5) == (0.0, 0.0)


def test_out_and_back_reverses_after_the_first_leg():
    prof = cli.out_and_back(speed=0.2, seconds=2.0)
    assert prof(1.0) == (0.2, 0.2)
    assert prof(3.0) == (-0.2, -0.2)
    assert prof(4.5) == (0.0, 0.0)


def test_spin_profile_turns_counter_clockwise_in_place():
    prof = cli.spin(speed=0.1, seconds=3.0)
    assert prof(1.0) == (-0.1, 0.1)
    assert prof(3.5) == (0.0, 0.0)


def test_single_pulse_sends_once_then_stays_silent():
    prof = cli.single_pulse(speed=0.2)
    assert prof(0.0) == (0.2, 0.2)
    assert prof(0.1) is None and prof(1.0) is None


def test_parser_accepts_addressing_overrides():
    args = cli.parser().parse_args(['--nordic', '0x11', '--st', '0x12', '--source', '0x01',
                                    'record', '--seconds', '10', '--csv', 'out.csv'])
    assert (args.nordic, args.st, args.source) == (0x11, 0x12, 0x01)
    assert args.command == 'record' and args.seconds == 10.0


def test_parser_rejects_period_below_minimum():
    with pytest.raises(SystemExit):
        cli.parser().parse_args(['record', '--csv', 'x.csv', '--period', '20'])

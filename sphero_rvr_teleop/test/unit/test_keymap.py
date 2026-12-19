# Copyright (c) 2026 Charly Huang. MIT License.
"""Key map (openspec add-teleop-tui)."""

import curses

import pytest
from rvr_teleop.keymap import Action, Direction, action_for

FORWARD, BACKWARD = Direction(1, 0), Direction(-1, 0)
LEFT, RIGHT = Direction(0, 1), Direction(0, -1)  # positive yaw turns left (REP 103)


@pytest.mark.parametrize('key,expected', [
    (ord('w'), FORWARD), (curses.KEY_UP, FORWARD),
    (ord('x'), BACKWARD), (curses.KEY_DOWN, BACKWARD),
    (ord('a'), LEFT), (curses.KEY_LEFT, LEFT),
    (ord('d'), RIGHT), (curses.KEY_RIGHT, RIGHT),
    (ord('q'), Direction(1, 1)), (ord('e'), Direction(1, -1)),
])
def test_direction_keys(key, expected):
    assert action_for(key) == expected


def test_backward_diagonals_move_towards_the_side_of_the_key():
    # Reversing to the rear left needs the nose to swing right, i.e. negative yaw.
    assert action_for(ord('z')) == Direction(-1, -1)
    assert action_for(ord('c')) == Direction(-1, 1)


@pytest.mark.parametrize('key,expected', [
    (ord('s'), Action.STOP), (ord(' '), Action.STOP),
    (ord('\n'), Action.TOGGLE_LOCK), (ord('\r'), Action.TOGGLE_LOCK),
    (curses.KEY_ENTER, Action.TOGGLE_LOCK),
    (ord('+'), Action.FASTER), (ord('='), Action.FASTER),
    (ord('-'), Action.SLOWER), (ord('_'), Action.SLOWER),
    (27, Action.QUIT),
])
def test_other_keys(key, expected):
    assert action_for(key) is expected


def test_letter_keys_work_with_caps_lock():
    assert action_for(ord('W')) == FORWARD
    assert action_for(ord('S')) is Action.STOP


@pytest.mark.parametrize('key', [-1, ord('v'), ord('5'), curses.KEY_RESIZE])
def test_unknown_keys_do_nothing(key):
    assert action_for(key) is None

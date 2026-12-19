# Copyright (c) 2026 Charly Huang. MIT License.
"""Which key does what."""

import curses
from enum import Enum
from typing import NamedTuple


class Direction(NamedTuple):
    """Signs of the forward and the yaw velocity; positive yaw turns left (REP 103)."""

    linear: int
    angular: int


class Action(Enum):
    STOP = 'stop'
    TOGGLE_LOCK = 'toggle lock'
    FASTER = 'faster'
    SLOWER = 'slower'
    QUIT = 'quit'


ESCAPE = 27

_KEYS = {
    ord('w'): Direction(1, 0), curses.KEY_UP: Direction(1, 0),
    ord('x'): Direction(-1, 0), curses.KEY_DOWN: Direction(-1, 0),
    ord('a'): Direction(0, 1), curses.KEY_LEFT: Direction(0, 1),
    ord('d'): Direction(0, -1), curses.KEY_RIGHT: Direction(0, -1),
    ord('q'): Direction(1, 1), ord('e'): Direction(1, -1),
    # Backwards the yaw sign flips, so that the robot moves towards the side of the key.
    ord('z'): Direction(-1, -1), ord('c'): Direction(-1, 1),
    ord('s'): Action.STOP, ord(' '): Action.STOP,
    ord('\n'): Action.TOGGLE_LOCK, ord('\r'): Action.TOGGLE_LOCK,
    curses.KEY_ENTER: Action.TOGGLE_LOCK,
    ord('+'): Action.FASTER, ord('='): Action.FASTER,
    ord('-'): Action.SLOWER, ord('_'): Action.SLOWER,
    ESCAPE: Action.QUIT,
}


def action_for(key):
    """Return the Direction or Action of a curses key code, or None."""
    if ord('A') <= key <= ord('Z'):
        key += ord('a') - ord('A')
    return _KEYS.get(key)

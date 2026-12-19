# Copyright (c) 2026 Charly Huang. MIT License.
"""The terminal, through curses."""

import curses

from rvr_teleop.view import Level

WAIT_MS = 20  # how long keys() waits for the first key


class Screen:

    def __init__(self, window):
        self._window = window
        self._styles = {level: curses.A_NORMAL for level in Level}
        self._styles[Level.TITLE] = curses.A_BOLD
        self._styles[Level.WARNING] = self._styles[Level.ERROR] = curses.A_BOLD
        if curses.has_colors():
            curses.use_default_colors()
            for number, (level, color) in enumerate((
                    (Level.GOOD, curses.COLOR_GREEN), (Level.WARNING, curses.COLOR_YELLOW),
                    (Level.ERROR, curses.COLOR_RED)), start=1):
                curses.init_pair(number, color, -1)
                self._styles[level] |= curses.color_pair(number)
        try:
            curses.curs_set(0)
        except curses.error:
            pass  # this terminal cannot hide the cursor

    def keys(self):
        """Return all waiting keys; wait up to WAIT_MS if there are none."""
        self._window.timeout(WAIT_MS)
        keys = []
        key = self._window.getch()
        self._window.timeout(0)
        while key != -1:
            keys.append(key)
            key = self._window.getch()
        return keys

    def draw(self, lines):
        height, width = self._window.getmaxyx()
        self._window.erase()
        for row, (text, level) in enumerate(lines[:height]):
            self._window.addnstr(row, 0, text, width - 1, self._styles[level])
        self._window.refresh()

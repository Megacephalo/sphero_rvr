# Copyright (c) 2026 Charly Huang. MIT License.
"""What to send to the robot: lock, hold to drive and stop burst.

A terminal reports presses and repeats of a key, never its release. A direction therefore stays
active for a hold time after each press (openspec add-teleop-tui, design D1). Times are seconds
on any monotonic clock. `problem` is the reason why the link is unhealthy, or None.
"""

import math
from typing import NamedTuple

from rvr_teleop.keymap import Action, Direction

FIRST_HOLD = 0.6   # bridges the desktop's delay before a held key starts to repeat
REPEAT_HOLD = 0.2  # between repeats, so also the time to stop after the release
STOP_BURST = 0.3   # keep sending zeros this long after locking
UNLOCK_PAUSE = 0.6  # Enter must rest this long before it unlocks, so holding it never does


class Velocity(NamedTuple):
    linear: float   # m/s
    angular: float  # rad/s


ZERO = Velocity(0.0, 0.0)


class Drive:

    def __init__(self, speed):
        self.speed = speed
        self.locked = True
        self.lock_reason = None
        self.quit_requested = False
        self._direction = None
        self._active_until = -math.inf
        self._stop_until = -math.inf
        self._last_toggle = -math.inf

    def press(self, action, now, problem):
        if isinstance(action, Direction):
            self._steer(action, now)
        elif action is Action.STOP:
            self._direction = None
        elif action is Action.FASTER:
            self.speed = self.speed.faster()
        elif action is Action.SLOWER:
            self.speed = self.speed.slower()
        elif action is Action.QUIT:
            self.quit_requested = True
            self._lock(now, None)
        elif action is Action.TOGGLE_LOCK:
            self._toggle_lock(now, problem)

    def command(self, now, problem):
        """Return the velocity to publish now, or None to publish nothing."""
        if not self.locked and problem is not None:
            self._lock(now, problem)
        if self.locked:
            return ZERO if now < self._stop_until else None
        if not self._is_active(now):
            return ZERO
        return Velocity(self._direction.linear * self.speed.linear,
                        self._direction.angular * self.speed.angular)

    def _is_active(self, now):
        return self._direction is not None and now < self._active_until

    def _steer(self, direction, now):
        if self.locked:
            return
        repeats = self._is_active(now) and direction == self._direction
        self._active_until = now + (REPEAT_HOLD if repeats else FIRST_HOLD)
        self._direction = direction

    def _toggle_lock(self, now, problem):
        repeats = now - self._last_toggle < UNLOCK_PAUSE
        self._last_toggle = now
        if not self.locked:
            self._lock(now, None)
            return
        if repeats:
            return
        self.lock_reason = problem
        if problem is None:
            self.locked = False

    def _lock(self, now, reason):
        if not self.locked:
            self._stop_until = now + STOP_BURST
        self.locked = True
        self.lock_reason = reason
        self._direction = None

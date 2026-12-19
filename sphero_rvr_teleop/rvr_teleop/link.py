# Copyright (c) 2026 Charly Huang. MIT License.
"""Is it safe to send commands to the robot? (openspec add-teleop-tui, design D3)

The delay is the local clock minus the stamp of a received odometry message, so it contains the
difference between both clocks. The controller judges commands by their stamp: a local clock that
is behind loses commands, one that is ahead prolongs the watchdog.
"""

from collections import deque

COMMAND_TYPE = 'geometry_msgs/msg/TwistStamped'
STALE_AFTER = 0.5     # s without odometry
MAX_DELAY = 0.3       # s, in either direction
CLOCK_ERROR = 1.0     # s; a larger delay is blamed on the clocks
SAMPLES = 10


class Link:

    def __init__(self):
        self._last_odometry = None
        self._delays = deque(maxlen=SAMPLES)

    @property
    def delay(self):
        """Smallest recent delay in seconds, so that single Wi-Fi spikes do not count."""
        return min(self._delays) if self._delays else None

    def on_odometry(self, now, delay):
        if self._last_odometry is not None and now - self._last_odometry > STALE_AFTER:
            self._delays.clear()
        self._last_odometry = now
        self._delays.append(delay)

    def problem(self, now, command_types):
        """Return why driving is unsafe, or None. `command_types`: types subscribed on /cmd_vel."""
        if not command_types:
            return 'no robot listens on /cmd_vel'
        if COMMAND_TYPE not in command_types:
            return 'the robot does not accept TwistStamped on /cmd_vel'
        if self._last_odometry is None:
            return 'no odometry from the robot'
        age = now - self._last_odometry
        if age > STALE_AFTER:
            return f'no odometry for {age:.1f} s'
        if self.delay < -MAX_DELAY or self.delay > CLOCK_ERROR:
            return f'the clocks disagree by {abs(self.delay):.1f} s'
        if self.delay > MAX_DELAY:
            return f'data arrives {self.delay:.1f} s late'
        return None

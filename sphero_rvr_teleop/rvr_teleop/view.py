# Copyright (c) 2026 Charly Huang. MIT License.
"""The screen as plain text lines with a severity level."""

from enum import Enum
import math
from typing import NamedTuple, Optional

from rvr_teleop.drive import Velocity
from rvr_teleop.speed import Speed


class Level(Enum):
    NORMAL = 0
    GOOD = 1
    WARNING = 2
    ERROR = 3
    TITLE = 4


class Pose(NamedTuple):
    x: float    # m
    y: float    # m
    yaw: float  # rad


class State(NamedTuple):
    speed: Speed
    locked: bool
    lock_reason: Optional[str]
    problem: Optional[str]
    delay: Optional[float]         # s
    command: Optional[Velocity]    # None while nothing is sent
    measured: Optional[Velocity]   # None without fresh data
    pose: Optional[Pose]


KEYS = (
    '   Q W E      forward / backward, W/X or up/down',
    '   A S D      turn, A/D or left/right; S stops',
    '   Z X C      Z/C back to the left / right',
    '',
    '   Hold a key to keep moving, release it to stop.',
    '   S or Space stop    +/- speed    Enter lock/unlock    Esc quit',
)


def render(state):
    """Return the screen as a list of (text, Level)."""
    lines = [(' Sphero RVR teleop', Level.TITLE), ('', Level.NORMAL)]
    lines += _lock_lines(state) + [_link_line(state), ('', Level.NORMAL)]
    speed = state.speed
    lines += [(text, Level.NORMAL) for text in (
        f' Speed setting  {speed.linear:5.2f} m/s   {speed.angular:5.2f} rad/s'
        f'   (max {speed.max_linear:.2f} / {speed.max_angular:.2f})',
        f' Command        {_velocity(state.command)}',
        f' Measured       {_velocity(state.measured)}',
        f' Position       {_pose(state.pose)}',
        '', *KEYS)]
    return lines


def _lock_lines(state):
    if not state.locked:
        return [(' DRIVING ENABLED: the robot moves when you press a key', Level.WARNING)]
    lines = [(' LOCKED: press Enter to enable driving', Level.NORMAL)]
    if state.lock_reason is not None:
        lines.append((f' Locked because: {state.lock_reason}', Level.WARNING))
    return lines


def _link_line(state):
    if state.problem is not None:
        return f' Link           {state.problem}', Level.ERROR
    return f' Link           ok, data delay {state.delay * 1e3:.0f} ms', Level.GOOD


def _velocity(velocity):
    if velocity is None:
        return '   -- m/s      -- rad/s'
    return f'{velocity.linear:+5.2f} m/s   {velocity.angular:+5.2f} rad/s'


def _pose(pose):
    if pose is None:
        return '   --'
    return f'x {pose.x:+.2f} m   y {pose.y:+.2f} m   heading {math.degrees(pose.yaw):+.0f} deg'

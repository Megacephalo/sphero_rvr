# Copyright (c) 2026 Charly Huang. MIT License.
"""Main loop with a fake terminal, robot and clock (openspec add-teleop-tui)."""

import pytest
from rvr_teleop.app import run
from rvr_teleop.drive import Drive, Velocity, ZERO
from rvr_teleop.speed import Speed

ENTER, ESCAPE, FORWARD = ord('\n'), 27, ord('w')
LOOP = 0.02


class Clock:

    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class Terminal:
    """Feeds keys at given times; `fail_at` raises an error from draw()."""

    def __init__(self, clock, keys, error=None, fail_at=None):
        self.clock, self.pending = clock, sorted(keys)
        self.error, self.fail_at = error, fail_at
        self.frames = []

    def keys(self):
        self.clock.sleep(LOOP)
        assert self.clock.now < 20.0, 'the program did not exit'
        due = [key for at, key in self.pending if at <= self.clock.now]
        self.pending = self.pending[len(due):]
        return due

    def draw(self, lines):
        self.frames.append('\n'.join(text for text, _ in lines))
        if self.fail_at is not None and self.clock.now >= self.fail_at:
            raise self.error


class Robot:
    delay, measured, pose = 0.01, None, None

    def __init__(self, clock, lost_at=float('inf')):
        self.clock, self.lost_at = clock, lost_at
        self.sent = []

    def update(self, now):
        self.problem = 'no odometry' if now >= self.lost_at else None

    def send(self, velocity):
        self.sent.append((self.clock.now, velocity))


def start(keys, lost_at=float('inf'), **terminal):
    clock = Clock()
    robot = Robot(clock, lost_at)
    terminal = Terminal(clock, keys, **terminal)
    run(terminal, robot, Drive(Speed()), clock=clock, sleep=clock.sleep)
    return robot.sent, terminal.frames


def test_nothing_is_sent_while_locked():
    sent, frames = start([(0.1, FORWARD), (1.0, ESCAPE)])
    assert sent == []
    assert 'LOCKED' in frames[-1]


def test_commands_are_sent_at_20_hz_while_unlocked():
    sent, _ = start([(0.1, ENTER), (2.1, ESCAPE)])
    driving = [at for at, _ in sent if at < 2.1]
    assert len(driving) / 2.0 == pytest.approx(20, abs=4)
    assert max(b - a for a, b in zip(driving, driving[1:])) < 0.1


def test_quitting_while_driving_ends_with_zeros():
    sent, _ = start([(0.1, ENTER), (0.5, FORWARD), (0.8, ESCAPE)])
    assert Velocity(0.2, 0.0) in [velocity for _, velocity in sent]
    tail = [velocity for at, velocity in sent if at > 0.85]
    assert len(tail) >= 3
    assert set(tail) == {ZERO}


def test_losing_the_link_stops_and_shows_why():
    sent, frames = start([(0.1, ENTER), (0.5, FORWARD), (2.0, ESCAPE)], lost_at=0.7)
    assert {velocity for at, velocity in sent if at > 0.75} == {ZERO}
    assert max(at for at, _ in sent) < 1.1
    assert 'no odometry' in frames[-1]


def test_interrupt_ends_with_zeros():
    sent, _ = start([(0.1, ENTER), (0.5, FORWARD)], error=KeyboardInterrupt(), fail_at=0.7)
    assert sent[-1][1] == ZERO


def test_crash_still_sends_zeros_and_is_reported():
    clock = Clock()
    robot = Robot(clock)
    terminal = Terminal(clock, [(0.1, ENTER), (0.5, FORWARD)], RuntimeError('boom'), 0.7)
    with pytest.raises(RuntimeError, match='boom'):
        run(terminal, robot, Drive(Speed()), clock=clock, sleep=clock.sleep)
    assert robot.sent[-1][1] == ZERO

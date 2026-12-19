# Copyright (c) 2026 Charly Huang. MIT License.
"""Main loop: keys in, commands and screen out.

`terminal` has keys() (waits a moment for keys) and draw(lines); `robot` has update(now), send(),
problem, delay, measured and pose. Both are replaced by fakes in the tests.
"""

import time

from rvr_teleop.keymap import Action, action_for
from rvr_teleop.view import State, render

PERIOD = 0.05  # s between commands


def run(terminal, robot, drive, clock=time.monotonic, sleep=time.sleep):
    """Run until the user quits. Whatever ends the loop, the robot is told to stop."""
    try:
        _loop(terminal, robot, drive, clock)
    except KeyboardInterrupt:
        pass
    finally:
        _stop(robot, drive, clock, sleep)


def _loop(terminal, robot, drive, clock):
    next_tick = clock()
    while not drive.quit_requested:
        keys = terminal.keys()
        now = clock()
        robot.update(now)
        for action in filter(None, map(action_for, keys)):
            drive.press(action, now, robot.problem)
        if now < next_tick:
            continue
        next_tick = max(next_tick + PERIOD, now)
        command = drive.command(now, robot.problem)
        if command is not None:
            robot.send(command)
        terminal.draw(render(State(
            speed=drive.speed, locked=drive.locked, lock_reason=drive.lock_reason,
            problem=robot.problem, delay=robot.delay, command=command,
            measured=robot.measured, pose=robot.pose)))


def _stop(robot, drive, clock, sleep):
    drive.press(Action.QUIT, clock(), None)
    while True:
        command = drive.command(clock(), None)
        if command is None:
            return
        robot.send(command)
        sleep(PERIOD)

# Copyright (c) 2026 Charly Huang. MIT License.
"""Entry point of `ros2 run sphero_rvr_teleop teleop`."""

from contextlib import contextmanager
import curses
import os
import signal
import sys
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rvr_teleop.app import run
from rvr_teleop.drive import Drive
from rvr_teleop.node import TeleopNode
from rvr_teleop.screen import Screen


def main():
    if not (sys.stdin.isatty() and sys.stdout.isatty()):
        print('teleop needs a terminal', file=sys.stderr)
        return 2
    # ROS must outlive Ctrl+C: the final stop commands are sent after it.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for number in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(number, _interrupt)
    try:
        node = TeleopNode()
    except ValueError as error:
        print(f'teleop: {error}', file=sys.stderr)
        rclpy.shutdown()
        return 2
    spinner = threading.Thread(target=_spin, args=(node,), daemon=True)
    spinner.start()
    try:
        curses.set_escdelay(25)
        with _quiet_stderr():
            curses.wrapper(lambda window: run(Screen(window), node, Drive(node.speed)))
    except KeyboardInterrupt:
        pass  # a second Ctrl+C while stopping
    finally:
        rclpy.shutdown()
        spinner.join(timeout=2.0)
        node.destroy_node()
    return 0


def _interrupt(_signal, _frame):
    raise KeyboardInterrupt


def _spin(node):
    try:
        rclpy.spin(node)
    except ExternalShutdownException:
        pass


@contextmanager
def _quiet_stderr():
    """Keep ROS log lines off the screen; they are still written to ~/.ros/log."""
    sys.stderr.flush()
    saved = os.dup(2)
    null = os.open(os.devnull, os.O_WRONLY)
    os.dup2(null, 2)
    try:
        yield
    finally:
        os.dup2(saved, 2)
        os.close(saved)
        os.close(null)

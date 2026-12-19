# Copyright (c) 2026 Charly Huang. MIT License.
"""launch_testing: the program in a real terminal drives the mock robot (spec: rvr-teleop)."""

import fcntl
import os
import pty
import struct
import subprocess
import termios
import threading
import time
import unittest

os.environ['ROS_DOMAIN_ID'] = '76'  # never the robot's domain: this test publishes /cmd_vel

from ament_index_python.packages import get_package_share_directory  # noqa: E402
from geometry_msgs.msg import TwistStamped  # noqa: E402
import launch  # noqa: E402
from launch.launch_description_sources import PythonLaunchDescriptionSource  # noqa: E402
import launch_testing.actions  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.time import Time  # noqa: E402

ENTER, ESCAPE, CTRL_C = b'\r', b'\x1b', b'\x03'


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(
        get_package_share_directory('sphero_rvr_bringup'), 'launch', 'rvr.launch.py')
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'hardware': 'mock', 'use_camera': 'false'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class Terminal:
    """Runs the program in a pseudo terminal, as a user would."""

    def __init__(self):
        self.master, slave = pty.openpty()
        fcntl.ioctl(slave, termios.TIOCSWINSZ, struct.pack('HHHH', 24, 80, 0, 0))

        def own_terminal():
            os.setsid()
            fcntl.ioctl(0, termios.TIOCSCTTY, 0)  # so that Ctrl+C reaches the program

        self.process = subprocess.Popen(
            ['ros2', 'run', 'sphero_rvr_teleop', 'teleop'], stdin=slave, stdout=slave,
            stderr=slave, env={**os.environ, 'TERM': 'xterm'}, preexec_fn=own_terminal)
        os.close(slave)
        self.output = b''
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        try:
            while True:
                self.output += os.read(self.master, 4096)
        except OSError:
            pass  # the program has exited

    def type(self, keys):
        os.write(self.master, keys)

    def close(self):
        if self.process.poll() is None:
            self.process.kill()
        self.process.wait()
        os.close(self.master)


class TestTeleop(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('teleop_probe')
        cls.odom, cls.commands = None, []
        cls.node.create_subscription(Odometry, '/odom', cls._on_odom, 10)
        cls.node.create_subscription(TwistStamped, '/cmd_vel', cls._on_command, 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_odom(cls, msg):
        cls.odom = msg

    @classmethod
    def _on_command(cls, msg):
        age = cls.node.get_clock().now() - Time.from_msg(msg.header.stamp)
        cls.commands.append((msg, age.nanoseconds * 1e-9))

    def setUp(self):
        self.commands.clear()
        self.terminal = Terminal()
        self.addCleanup(self.terminal.close)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def spin_until(self, condition, seconds, message):
        end = time.monotonic() + seconds
        while not condition():
            self.assertLess(time.monotonic(), end, f'{message}\n{self.terminal.output[-1500:]}')
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def hold(self, key, seconds):
        """Type like a held key: one press, 0.5 s of silence, then 30 repeats per second."""
        end = time.monotonic() + seconds
        self.terminal.type(key)
        self.spin_for(0.5)
        while time.monotonic() < end:
            self.terminal.type(key)
            self.spin_for(0.033)

    def unlock(self):
        self.spin_until(lambda: self.odom is not None, 20.0, 'no /odom from the mock robot')
        self.spin_until(lambda: b'teleop' in self.terminal.output, 10.0, 'no screen')
        for _ in range(8):  # refused until the program has found the robot
            self.terminal.type(ENTER)
            self.spin_for(1.0)
            if self.commands:
                return
        self.fail(f'could not unlock\n{self.terminal.output[-1500:]}')

    def speeds(self):
        return [msg.twist.linear.x for msg, _ in self.commands]

    def test_1_drives_only_after_unlocking_and_stops_on_release(self):
        self.spin_until(lambda: self.odom is not None, 20.0, 'no /odom from the mock robot')
        self.spin_until(lambda: b'teleop' in self.terminal.output, 10.0, 'no screen')
        self.hold(b'w', 1.0)
        self.assertEqual(self.commands, [], 'commands were sent while locked')

        self.unlock()
        self.assertEqual(set(self.speeds()), {0.0})
        x0 = self.odom.pose.pose.position.x
        self.commands.clear()
        self.hold(b'w', 2.0)
        first = self.speeds().index(0.2)
        self.assertEqual(set(self.speeds()[first:]), {0.2}, 'the command dropped while held')
        self.assertAlmostEqual(self.odom.pose.pose.position.x - x0, 0.4, delta=0.1)
        self.assertEqual({msg.header.frame_id for msg, _ in self.commands}, {'base_link'})
        self.assertLess(max(age for _, age in self.commands), 0.3)

        self.spin_for(1.0)
        self.assertEqual(self.speeds()[-1], 0.0)
        self.assertAlmostEqual(self.odom.twist.twist.linear.x, 0.0, places=3)

        self.terminal.type(ESCAPE)
        self.spin_until(lambda: self.terminal.process.poll() is not None, 5.0, 'still running')
        self.assertEqual(self.terminal.process.returncode, 0)

    def test_2_escape_while_driving_stops_the_robot(self):
        self.leave_while_driving(ESCAPE)
        self.assertEqual(self.terminal.process.returncode, 0)

    def test_3_ctrl_c_while_driving_stops_the_robot(self):
        self.leave_while_driving(CTRL_C)

    def leave_while_driving(self, key):
        self.unlock()
        self.hold(b'w', 1.0)
        self.assertEqual(self.speeds()[-1], 0.2)
        self.terminal.type(key)
        self.spin_until(lambda: self.terminal.process.poll() is not None, 5.0, 'still running')
        self.spin_for(0.2)
        self.assertGreaterEqual(len(self.speeds()), 3)
        self.assertEqual(set(self.speeds()[-3:]), {0.0})
        self.assertNotIn(b'Traceback', self.terminal.output)

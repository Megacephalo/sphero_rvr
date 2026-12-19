# Copyright (c) 2026 Charly Huang. MIT License.
"""ROS side: sends commands and watches the robot's odometry."""

import math
import time

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from rvr_teleop.drive import Velocity
from rvr_teleop.link import Link, STALE_AFTER
from rvr_teleop.speed import Speed
from rvr_teleop.view import Pose


class TeleopNode(Node):

    def __init__(self, **kwargs):
        super().__init__('rvr_teleop', **kwargs)
        defaults = Speed()
        try:
            self.speed = Speed(
                linear=self.declare_parameter('linear_speed', defaults.linear).value,
                angular=self.declare_parameter('angular_speed', defaults.angular).value,
                max_linear=self.declare_parameter('max_linear_speed', defaults.max_linear).value,
                max_angular=self.declare_parameter(
                    'max_angular_speed', defaults.max_angular).value)
        except ValueError:
            self.destroy_node()
            raise
        self.problem, self.delay, self.measured, self.pose = None, None, None, None
        self._link = Link()
        self._wheel = self._fused = None  # (arrival time, message)
        self._commands = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_wheel_odometry, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_fused_odometry, 10)

    def on_wheel_odometry(self, msg, now=None):
        now = time.monotonic() if now is None else now
        delay = self.get_clock().now() - Time.from_msg(msg.header.stamp)
        self._link.on_odometry(now, delay.nanoseconds * 1e-9)
        self._wheel = (now, msg)

    def on_fused_odometry(self, msg, now=None):
        self._fused = (time.monotonic() if now is None else now, msg)

    def update(self, now):
        """Refresh problem, delay, measured and pose."""
        subscriptions = self.get_subscriptions_info_by_topic(self._commands.topic_name)
        self.problem = self._link.problem(now, {info.topic_type for info in subscriptions})
        self.delay = self._link.delay
        self.measured = self.pose = None
        for latest in (self._fused, self._wheel):  # the EKF includes the IMU, so prefer it
            if latest is not None and now - latest[0] <= STALE_AFTER:
                self.measured, self.pose = _velocity(latest[1]), _pose(latest[1])
                return

    def command_message(self, velocity):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = float(velocity.linear)
        msg.twist.angular.z = float(velocity.angular)
        return msg

    def send(self, velocity):
        self._commands.publish(self.command_message(velocity))


def _velocity(msg):
    return Velocity(msg.twist.twist.linear.x, msg.twist.twist.angular.z)


def _pose(msg):
    position, q = msg.pose.pose.position, msg.pose.pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return Pose(position.x, position.y, yaw)

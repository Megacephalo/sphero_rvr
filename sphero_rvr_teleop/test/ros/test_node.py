# Copyright (c) 2026 Charly Huang. MIT License.
"""ROS side of the teleop program, without a robot (openspec add-teleop-tui)."""

import math
import os

os.environ['ROS_DOMAIN_ID'] = '77'  # never the robot's domain: these tests publish /cmd_vel

from nav_msgs.msg import Odometry  # noqa: E402
import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rvr_teleop.drive import Velocity  # noqa: E402
from rvr_teleop.node import TeleopNode  # noqa: E402


@pytest.fixture
def make_node():
    rclpy.init()
    nodes = []

    def make(**parameters):
        nodes.append(TeleopNode(parameter_overrides=[
            Parameter(name, value=value) for name, value in parameters.items()]))
        return nodes[-1]
    yield make
    for node in nodes:
        node.destroy_node()
    rclpy.shutdown()


def odometry(node, speed=0.1, x=1.0, yaw=0.5, age=0.0):
    msg = Odometry()
    stamp = node.get_clock().now() - rclpy.duration.Duration(seconds=age)
    msg.header.stamp = stamp.to_msg()
    msg.pose.pose.position.x = x
    msg.pose.pose.orientation.z = math.sin(yaw / 2)
    msg.pose.pose.orientation.w = math.cos(yaw / 2)
    msg.twist.twist.linear.x = speed
    return msg


def test_speed_comes_from_the_parameters(make_node):
    speed = make_node(linear_speed=0.1, max_angular_speed=1.5).speed
    assert (speed.linear, speed.angular) == (0.1, 1.0)
    assert (speed.max_linear, speed.max_angular) == (0.5, 1.5)


def test_invalid_speed_is_refused(make_node):
    with pytest.raises(ValueError):
        make_node(linear_speed=3.0)


def test_command_message_is_stamped_now_in_the_base_frame(make_node):
    node = make_node()
    msg = node.command_message(Velocity(0.2, -1.0))
    age = node.get_clock().now() - rclpy.time.Time.from_msg(msg.header.stamp)
    assert 0 <= age.nanoseconds < 50e6
    assert msg.header.frame_id == 'base_link'
    assert (msg.twist.linear.x, msg.twist.angular.z) == (0.2, -1.0)


def test_without_a_robot_there_is_a_problem_and_no_data(make_node):
    node = make_node()
    node.update(100.0)
    assert 'no robot' in node.problem
    assert node.measured is None
    assert node.pose is None


def test_delay_is_measured_from_the_odometry_stamp(make_node):
    node = make_node()
    node.on_wheel_odometry(odometry(node, age=0.2), now=100.0)
    node.update(100.0)
    assert node.delay == pytest.approx(0.2, abs=0.05)


def test_fused_odometry_is_preferred_and_wheel_odometry_is_the_fallback(make_node):
    node = make_node()
    node.on_fused_odometry(odometry(node, speed=0.3, x=3.0, yaw=-0.5), now=100.0)
    node.on_wheel_odometry(odometry(node, speed=0.1, x=1.0), now=100.4)
    node.update(100.4)
    assert node.measured.linear == pytest.approx(0.3)
    assert node.pose.yaw == pytest.approx(-0.5)
    node.update(100.8)  # fused data is stale now
    assert node.measured.linear == pytest.approx(0.1)
    assert node.pose.x == pytest.approx(1.0)
    node.update(102.0)
    assert node.measured is None
    assert node.pose is None

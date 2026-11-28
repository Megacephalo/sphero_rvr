"""launch_testing: display.launch.py publishes the expanded robot description."""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(
        get_package_share_directory('sphero_rvr_description'), 'launch', 'display.launch.py')
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'rviz': 'false', 'model': 'base', 'hardware': 'mock'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestRobotDescriptionIsPublished(unittest.TestCase):

    def test_robot_description_contains_base_link(self):
        rclpy.init()
        node = rclpy.create_node('display_launch_probe')
        received = []
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, '/robot_description', received.append, qos)
        deadline = time.time() + 15.0
        while not received and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
        rclpy.shutdown()
        self.assertTrue(received, 'no /robot_description received')
        self.assertIn('name="base_link"', received[0].data)
        self.assertIn('mock_components/GenericSystem', received[0].data)

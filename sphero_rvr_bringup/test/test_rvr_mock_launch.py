"""launch_testing: full stack with hardware:=mock (spec: rvr-bringup)."""

import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from geometry_msgs.msg import TwistStamped
import launch
from launch.launch_description_sources import PythonLaunchDescriptionSource
import launch_testing.actions
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
import pytest
import rclpy
from rclpy.duration import Duration
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage


@pytest.mark.launch_test
def generate_test_description():
    launch_file = os.path.join(
        get_package_share_directory('sphero_rvr_bringup'), 'launch', 'rvr.launch.py')
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(launch_file),
            launch_arguments={'hardware': 'mock', 'use_ekf': 'true',
                              'use_camera': 'false'}.items()),
        launch_testing.actions.ReadyToTest(),
    ])


class TestMockStack(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('rvr_mock_probe')
        cls.odom = None
        cls.joints = None
        cls.node.create_subscription(Odometry, '/odom', cls._on_odom, 10)
        cls.node.create_subscription(JointState, '/joint_states', cls._on_joints, 10)
        cls.cmd = cls.node.create_publisher(TwistStamped, '/cmd_vel', 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_odom(cls, msg):
        cls.odom = msg

    @classmethod
    def _on_joints(cls, msg):
        cls.joints = msg

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def drive_for(self, seconds, speed, stamp_age=0.0):
        cmd = TwistStamped()
        cmd.header.frame_id = 'base_link'
        cmd.twist.linear.x = speed
        end = time.time() + seconds
        while time.time() < end:
            stamp = self.node.get_clock().now() - Duration(seconds=stamp_age)
            cmd.header.stamp = stamp.to_msg()
            self.cmd.publish(cmd)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def assert_wheels_stopped(self):
        self.assertIsNotNone(self.joints)
        velocities = dict(zip(self.joints.name, self.joints.velocity))
        self.assertAlmostEqual(velocities['left_wheel_joint'], 0.0, places=6)
        self.assertAlmostEqual(velocities['right_wheel_joint'], 0.0, places=6)

    def test_1_all_controllers_become_active(self):
        client = self.node.create_client(ListControllers, '/controller_manager/list_controllers')
        self.assertTrue(client.wait_for_service(timeout_sec=15.0))
        wanted = {'diff_drive_controller', 'joint_state_broadcaster', 'imu_sensor_broadcaster'}
        deadline = time.time() + 15.0
        active = set()
        while time.time() < deadline and not wanted <= active:
            future = client.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)
            if future.result():
                active = {c.name for c in future.result().controller if c.state == 'active'}
            time.sleep(0.2)
        self.assertTrue(wanted <= active, f'active controllers: {active}')

    def test_2_constant_command_moves_the_odometry(self):
        self.spin_for(1.0)
        self.assertIsNotNone(self.odom, 'no /odom received')
        x0 = self.odom.pose.pose.position.x
        self.drive_for(2.0, speed=0.2)
        self.spin_for(0.3)
        dx = self.odom.pose.pose.position.x - x0
        self.assertAlmostEqual(dx, 0.4, delta=0.04 + 0.06)  # 10 % plus ramp-up limits
        self.assertLess(abs(self.odom.pose.pose.position.y), 0.01)

    def test_3_wheels_stop_when_commands_stop(self):
        self.spin_for(1.0)  # longer than cmd_vel_timeout (0.5 s)
        self.assert_wheels_stopped()

    def test_4_only_the_ekf_publishes_odom_tf(self):
        # Humble's diff_drive_controller always creates a /tf publisher and only sends on it
        # when enable_odom_tf is true, so check the parameter rather than the publisher list.
        client = self.node.create_client(GetParameters, '/diff_drive_controller/get_parameters')
        self.assertTrue(client.wait_for_service(timeout_sec=5.0))
        future = client.call_async(GetParameters.Request(names=['enable_odom_tf']))
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        self.assertFalse(future.result().values[0].bool_value)
        publishers = {info.node_name for info in
                      self.node.get_publishers_info_by_topic('/tf')}
        self.assertIn('ekf_filter_node', publishers)
        transforms = []
        self.node.create_subscription(
            TFMessage, '/tf',
            lambda m: transforms.extend(t for t in m.transforms
                                        if t.child_frame_id == 'base_link'), 10)
        self.spin_for(1.0)
        self.assertTrue(transforms, 'no odom -> base_link transform on /tf')
        for t in transforms:
            self.assertEqual(t.header.frame_id, 'odom')
            self.assertTrue(math.isfinite(t.transform.translation.x))
            self.assertTrue(math.isfinite(t.transform.rotation.w))

    def test_5_cmd_vel_accepts_only_timestamped_commands(self):
        subscriptions = self.node.get_subscriptions_info_by_topic('/cmd_vel')
        self.assertIn('diff_drive_controller', {info.node_name for info in subscriptions})
        self.assertEqual({info.topic_type for info in subscriptions},
                         {'geometry_msgs/msg/TwistStamped'})

    def test_6_late_commands_are_not_executed(self):
        # Only meaningful together with test_2, which proves that fresh commands do arrive.
        self.spin_for(0.5)
        self.assertIsNotNone(self.odom, 'no /odom received')
        x0 = self.odom.pose.pose.position.x
        self.drive_for(1.0, speed=0.2, stamp_age=1.0)  # older than cmd_vel_timeout (0.5 s)
        self.assert_wheels_stopped()
        self.assertAlmostEqual(self.odom.pose.pose.position.x, x0, places=4)

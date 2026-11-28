# Copyright (c) 2026 Charly Huang. MIT License.
"""Bring up the Sphero RVR: description, ros2_control, controllers and (optionally) the EKF."""

import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from rvr_bringup import params
import xacro


def _setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    hardware, prefix = arg('hardware'), arg('prefix')
    use_ekf = arg('use_ekf').lower() == 'true'
    description_share = FindPackageShare('sphero_rvr_description').perform(context)

    out_dir = tempfile.mkdtemp(prefix='sphero_rvr_')
    controllers = params.write_yaml(
        params.controller_parameters(arg('params_file'), arg('calibration_file'), use_ekf,
                                     prefix),
        os.path.join(out_dir, 'controllers.yaml'))
    ekf = params.write_yaml(params.ekf_parameters(arg('ekf_file'), prefix),
                            os.path.join(out_dir, 'ekf.yaml'))

    robot_description = xacro.process_file(
        os.path.join(description_share, 'model', 'sphero_rvr.urdf.xacro'),
        mappings={'hardware': hardware, 'prefix': prefix, 'port': arg('port'),
                  'calibration_file': arg('calibration_file'),
                  'controllers_file': controllers}).toxml()

    remaps = [('/diff_drive_controller/cmd_vel_unstamped', '/cmd_vel'),
              ('/diff_drive_controller/odom', '/odom'),
              ('/imu_sensor_broadcaster/imu', '/imu/data')]

    def spawner(name):
        return Node(package='controller_manager', executable='spawner',
                    arguments=[name, '--controller-manager', '/controller_manager'],
                    output='screen')

    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}], output='screen'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[{'robot_description': robot_description}, controllers],
             remappings=remaps, output='screen'),
        spawner('joint_state_broadcaster'),
        spawner('imu_sensor_broadcaster'),
        spawner('diff_drive_controller'),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[ekf], output='screen',
             condition=IfCondition(str(use_ekf).lower())),
    ]


def generate_launch_description():
    bringup = FindPackageShare('sphero_rvr_bringup')
    description = FindPackageShare('sphero_rvr_description')
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='real', choices=['real', 'mock'],
                              description='ros2_control backend (gazebo/isaac are started by '
                                          'their simulators)'),
        DeclareLaunchArgument('use_ekf', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('prefix', default_value='',
                              description='frame prefix; the base frame is <prefix>base_link'),
        DeclareLaunchArgument('port', default_value='/dev/ttyTHS1'),
        DeclareLaunchArgument('params_file', default_value=[bringup, '/config/controllers.yaml']),
        DeclareLaunchArgument('ekf_file', default_value=[bringup, '/config/ekf.yaml']),
        DeclareLaunchArgument('calibration_file',
                              default_value=[description, '/config/calibration.yaml']),
        OpaqueFunction(function=_setup),
    ])

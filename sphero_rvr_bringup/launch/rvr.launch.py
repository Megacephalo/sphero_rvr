# Copyright (c) 2026 Charly Huang. MIT License.
"""Bring up the Sphero RVR: description, ros2_control, controllers, the EKF and the ZED 2i.

The single entry point of the ROS stack. The EKF and the camera can be switched off.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from rvr_bringup import params
import xacro


def _camera(params_file):
    # The wrapper publishes no TF: the camera is part of the robot model, below base_link. Its own
    # odometry stays available on /zed2i/zed_node/odom.
    try:
        share = get_package_share_directory('zed_wrapper')
    except PackageNotFoundError as error:
        raise RuntimeError('zed_wrapper is not installed: build zed-ros2-wrapper, or pass '
                           'use_camera:=false to start the chassis alone') from error
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'zed_camera.launch.py')),
        launch_arguments={'camera_model': 'zed2i', 'camera_name': 'zed2i',
                          'publish_tf': 'false', 'publish_map_tf': 'false',
                          'publish_urdf': 'false',
                          'ros_params_override_path': params_file}.items())


def _setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    hardware, prefix = arg('hardware'), arg('prefix')
    use_ekf = arg('use_ekf').lower() == 'true'
    use_camera = arg('use_camera').lower() == 'true'
    camera = [_camera(arg('zed_params_file'))] if use_camera else []
    model = 'whole_model.urdf.xacro' if use_camera else 'sphero_rvr.urdf.xacro'
    description_share = FindPackageShare('sphero_rvr_description').perform(context)

    out_dir = tempfile.mkdtemp(prefix='sphero_rvr_')
    controllers = params.write_yaml(
        params.controller_parameters(arg('params_file'), arg('calibration_file'), use_ekf,
                                     prefix),
        os.path.join(out_dir, 'controllers.yaml'))
    ekf = params.write_yaml(params.ekf_parameters(arg('ekf_file'), prefix),
                            os.path.join(out_dir, 'ekf.yaml'))

    robot_description = xacro.process_file(
        os.path.join(description_share, 'model', model),
        mappings={'hardware': hardware, 'prefix': prefix, 'port': arg('port'),
                  'calibration_file': arg('calibration_file'),
                  'controllers_file': controllers}).toxml()

    remaps = [('/diff_drive_controller/cmd_vel', '/cmd_vel'),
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
        *camera,
    ]


def generate_launch_description():
    bringup = FindPackageShare('sphero_rvr_bringup')
    description = FindPackageShare('sphero_rvr_description')
    return LaunchDescription([
        DeclareLaunchArgument('hardware', default_value='real', choices=['real', 'mock'],
                              description='ros2_control backend (gazebo/isaac are started by '
                                          'their simulators)'),
        DeclareLaunchArgument('use_ekf', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('use_camera', default_value='true', choices=['true', 'false'],
                              description='start the ZED 2i and add it to the robot model '
                                          '(needs zed_wrapper)'),
        DeclareLaunchArgument('zed_params_file',
                              default_value=[bringup, '/config/zed_camera.yaml'],
                              description='zed_wrapper parameter overrides'),
        DeclareLaunchArgument('prefix', default_value='',
                              description='frame prefix; the base frame is <prefix>base_link'),
        DeclareLaunchArgument('port', default_value='/dev/ttyTHS1'),
        DeclareLaunchArgument('params_file', default_value=[bringup, '/config/controllers.yaml']),
        DeclareLaunchArgument('ekf_file', default_value=[bringup, '/config/ekf.yaml']),
        DeclareLaunchArgument('calibration_file',
                              default_value=[description, '/config/calibration.yaml']),
        OpaqueFunction(function=_setup),
    ])

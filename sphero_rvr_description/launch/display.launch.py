# Copyright (c) 2026 Charly Huang. GPLv3.
"""Display the Sphero RVR model: robot_state_publisher, joint_state_publisher and RViz."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import (Command, FindExecutable, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('sphero_rvr_description')
    model = LaunchConfiguration('model')
    xacro_file = PathJoinSubstitution([share, 'model', PythonExpression([
        "'whole_model.urdf.xacro' if '", model, "' == 'platform' else 'sphero_rvr.urdf.xacro'"])])
    description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ', xacro_file,
        ' hardware:=', LaunchConfiguration('hardware'),
        ' prefix:=', LaunchConfiguration('prefix')]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='base', choices=['base', 'platform'],
                              description='base: RVR only; platform: RVR + housing + ZED 2i'),
        DeclareLaunchArgument('hardware', default_value='mock',
                              choices=['real', 'mock', 'gazebo', 'isaac'],
                              description='ros2_control backend written into the description'),
        DeclareLaunchArgument('prefix', default_value='', description='frame name prefix'),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('rviz_config',
                              default_value=PathJoinSubstitution([share, 'rviz', 'display.rviz'])),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}], output='screen'),
        Node(package='joint_state_publisher', executable='joint_state_publisher'),
        Node(package='rviz2', executable='rviz2', output='screen',
             arguments=['-d', LaunchConfiguration('rviz_config')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

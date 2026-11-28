#!/usr/bin/env python3

from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.conditions import IfCondition

def generate_launch_description():
    urdf_file_arg = DeclareLaunchArgument(
        'urdf_file',
        default_value=str(Path(FindPackageShare('sphero_rvr_description').find('sphero_rvr_description')) / 'model' / 'whole_model.urdf.xacro'),
        description='Path to the URDF file'
    )
    
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=str(Path(FindPackageShare('robot_playground').find('robot_playground')) / 'params' / 'sphero_rvr_view.rviz'),
        description='Path to the RViz configuration file'
    )

    enable_rviz2_arg = DeclareLaunchArgument(
        'enable_rviz2',
        default_value='false',
        description='Enable Rviz2'
    )

    return LaunchDescription([
        urdf_file_arg,
        rviz_config_arg,
        enable_rviz2_arg,
        # Robot State Publisher Node
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[
                {'robot_description': ParameterValue(Command(['xacro ', LaunchConfiguration('urdf_file')]), value_type=str)}
            ]
        ),
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            condition=IfCondition(LaunchConfiguration('enable_rviz2')),
            name='rviz2',
            output='screen',
            arguments=['-d', LaunchConfiguration('rviz_config')]
        )
    ])
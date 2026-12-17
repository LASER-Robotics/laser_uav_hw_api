"""Stream configured external odometry to PX4's EKF2."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.substitutions import PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    uav_name = os.environ['UAV_NAME']
    if not uav_name:
        raise ValueError('UAV_NAME must not be empty')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value=PythonExpression(['"', os.getenv('REAL_UAV', 'true'), '" == "false"']),
            description='Whether to use simulation time.'),
        DeclareLaunchArgument(
            'bridge_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('laser_uav_hw_api'), 'params', 'odometry_px4_bridge.yaml'
            ]),
            description='ROS 2 parameters YAML for the odometry bridge.'),
        DeclareLaunchArgument(
            'params_file',
            default_value=LaunchConfiguration('bridge_file'),
            description='ROS 2 parameters YAML for the odometry bridge.'),
        Node(
            package='laser_uav_hw_api',
            executable='odometry_px4_bridge',
            namespace=uav_name,
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {
                    'uav_name': uav_name,
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                }]),
    ])

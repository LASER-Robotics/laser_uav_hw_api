"""Stream configured external odometry to PX4's EKF2."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'uav_name',
            default_value=EnvironmentVariable('UAV_NAME', default_value='uav1')),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument(
            'bridge_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('laser_uav_hw_api'), 'params', 'fast_lio_px4_bridge.yaml'
            ]),
            description='ROS 2 parameters YAML for the odometry bridge.'),
        Node(
            package='laser_uav_hw_api',
            executable='fast_lio_px4_bridge',
            namespace=LaunchConfiguration('uav_name'),
            output='screen',
            parameters=[
                LaunchConfiguration('bridge_file'),
                {
                    'uav_name': LaunchConfiguration('uav_name'),
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                }]),
    ])

"""Runs Cartographer 2D SLAM against a chosen scan topic.

Used for all three mapping runs in this project (ground truth, raw
/scan, filtered /scan_filtered) -- only the `scan_topic` argument
changes between them, so the underlying config and node setup stay
identical and the resulting maps are directly comparable.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    scan_topic_arg = DeclareLaunchArgument(
        'scan_topic', default_value='/scan',
        description='LaserScan topic to feed into Cartographer.',
    )

    workspace_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    config_dir = os.path.join(workspace_root, 'config', 'cartographer')

    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        arguments=[
            '-configuration_directory', config_dir,
            '-configuration_basename', 'mapping.lua',
        ],
        remappings=[
            ('scan', LaunchConfiguration('scan_topic')),
            ('imu', '/bno055/imu_raw'),
        ],
    )

    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        arguments=['-resolution', '0.05', '-publish_period_sec', '1.0'],
    )

    return LaunchDescription([
        scan_topic_arg,
        cartographer_node,
        occupancy_grid_node,
    ])

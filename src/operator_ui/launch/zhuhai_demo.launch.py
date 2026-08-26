# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Start the Zhuhai offline-map UI with two demo vessels."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import os


def generate_launch_description() -> LaunchDescription:
    """Build one self-contained operator UI demonstration."""
    tile_root = LaunchConfiguration('tile_root_path')
    port = LaunchConfiguration('port')

    return LaunchDescription([
        DeclareLaunchArgument(
            'tile_root_path',
            default_value=os.environ.get('MARINE_TILE_ROOT', ''),
            description='Root of the offline Baidu PNG tile pyramid',
        ),
        DeclareLaunchArgument(
            'port',
            default_value='8765',
            description='Local HTTP port for the operator UI',
        ),
        Node(
            package='simulation',
            executable='s175_waypoint_demo',
            name='s175_waypoint_demo',
            output='screen',
        ),
        Node(
            package='marine_operator_ui',
            executable='operator_ui_demo',
            name='operator_ui_demo_vessel_2',
            parameters=[{'vessel_ids': ['vessel_2']}],
            output='screen',
        ),
        Node(
            package='marine_operator_ui',
            executable='operator_ui',
            name='operator_ui',
            parameters=[{
                'prefer_gps_position': False,
                'tile_root_path': tile_root,
                'origin_latitude_deg': 22.3601885,
                'origin_longitude_deg': 113.5894056,
                'http_port': ParameterValue(port, value_type=int),
            }],
            output='screen',
        ),
    ])

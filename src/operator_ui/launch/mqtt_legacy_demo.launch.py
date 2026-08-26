# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Display legacy MQTT 0411 vessel telemetry on the operator map."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Start the MQTT bridge and operator UI without demo vessels."""
    broker_host = LaunchConfiguration('broker_host')
    broker_port = LaunchConfiguration('broker_port')
    vessel_id = LaunchConfiguration('vessel_id')
    state_topic = LaunchConfiguration('state_topic')
    control_topic = LaunchConfiguration('control_topic')
    tile_root = LaunchConfiguration('tile_root_path')
    http_bind = LaunchConfiguration('http_bind_address')
    http_port = LaunchConfiguration('http_port')
    origin_latitude = LaunchConfiguration('origin_latitude_deg')
    origin_longitude = LaunchConfiguration('origin_longitude_deg')
    speed_scale = LaunchConfiguration('speed_scale_to_m_s')

    return LaunchDescription([
        DeclareLaunchArgument('broker_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('broker_port', default_value='1883'),
        DeclareLaunchArgument('vessel_id', default_value='vessel_1'),
        DeclareLaunchArgument('state_topic', default_value='0411'),
        DeclareLaunchArgument('control_topic', default_value='0361'),
        DeclareLaunchArgument(
            'tile_root_path',
            default_value='',
        ),
        DeclareLaunchArgument(
            'http_bind_address',
            default_value='127.0.0.1',
        ),
        DeclareLaunchArgument('http_port', default_value='8765'),
        DeclareLaunchArgument(
            'origin_latitude_deg',
            default_value='22.3601885',
        ),
        DeclareLaunchArgument(
            'origin_longitude_deg',
            default_value='113.5894056',
        ),
        DeclareLaunchArgument('speed_scale_to_m_s', default_value='1.0'),
        Node(
            package='simulation',
            executable='mqtt_legacy_bridge',
            name='mqtt_legacy_bridge',
            parameters=[{
                'broker_host': broker_host,
                'broker_port': ParameterValue(broker_port, value_type=int),
                'vessel_id': vessel_id,
                'state_topic': ParameterValue(
                    state_topic,
                    value_type=str,
                ),
                'control_topic': ParameterValue(
                    control_topic,
                    value_type=str,
                ),
                'enable_control_publish': False,
                'origin_latitude_deg': ParameterValue(
                    origin_latitude,
                    value_type=float,
                ),
                'origin_longitude_deg': ParameterValue(
                    origin_longitude,
                    value_type=float,
                ),
                'speed_scale_to_m_s': ParameterValue(
                    speed_scale,
                    value_type=float,
                ),
            }],
            output='screen',
        ),
        Node(
            package='marine_operator_ui',
            executable='operator_ui',
            name='operator_ui',
            parameters=[{
                'prefer_gps_position': True,
                'tile_root_path': tile_root,
                'origin_latitude_deg': ParameterValue(
                    origin_latitude,
                    value_type=float,
                ),
                'origin_longitude_deg': ParameterValue(
                    origin_longitude,
                    value_type=float,
                ),
                'http_bind_address': http_bind,
                'http_port': ParameterValue(http_port, value_type=int),
            }],
            output='screen',
        ),
    ])

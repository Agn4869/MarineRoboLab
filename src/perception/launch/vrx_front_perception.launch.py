# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Connect the minimal front-camera and front-LiDAR VRX pipeline."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    """Create a parameterized VRX launch without hard-coding node logic."""
    use_sim_time = LaunchConfiguration('use_sim_time')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('enable_yolo', default_value='false'),
        DeclareLaunchArgument('model_path', default_value=''),
        DeclareLaunchArgument(
            'image_topic',
            default_value=(
                '/wamv/sensors/cameras/front_camera_sensor/image_raw'
            ),
        ),
        DeclareLaunchArgument(
            'camera_info_topic',
            default_value=(
                '/wamv/sensors/cameras/front_camera_sensor/'
                'optical/camera_info'
            ),
        ),
        DeclareLaunchArgument(
            'pointcloud_topic',
            default_value=(
                '/wamv/sensors/lidars/front_lidar_sensor/points'
            ),
        ),
        DeclareLaunchArgument(
            'base_frame',
            default_value='wamv/wamv/base_link',
        ),
        DeclareLaunchArgument(
            'camera_frame',
            default_value=(
                'wamv/wamv/base_link/front_camera_sensor_optical'
            ),
        ),
        DeclareLaunchArgument(
            'pointcloud_frame',
            default_value='wamv/wamv/front_lidar_link',
        ),
        DeclareLaunchArgument(
            'output_topic',
            default_value='/perception/tracked_obstacles',
        ),
        Node(
            package='marine_perception',
            executable='yolo_detector',
            name='yolo_detector',
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_yolo')),
            parameters=[{
                'use_sim_time': ParameterValue(
                    use_sim_time,
                    value_type=bool,
                ),
                'image_topic': LaunchConfiguration('image_topic'),
                'detections_topic': '/perception/detections',
                'annotated_topic': '/perception/debug/yolo_image',
                'model_path': LaunchConfiguration('model_path'),
            }],
        ),
        Node(
            package='marine_perception',
            executable='lidar_camera_fusion',
            name='lidar_camera_fusion',
            output='screen',
            parameters=[{
                'use_sim_time': ParameterValue(
                    use_sim_time,
                    value_type=bool,
                ),
                'camera_info_topic': LaunchConfiguration(
                    'camera_info_topic'
                ),
                'detections_topic': '/perception/detections',
                'pointcloud_topic': LaunchConfiguration(
                    'pointcloud_topic'
                ),
                'output_topic': LaunchConfiguration('output_topic'),
                'base_frame': LaunchConfiguration('base_frame'),
                'camera_frame': LaunchConfiguration('camera_frame'),
                'pointcloud_frame': LaunchConfiguration(
                    'pointcloud_frame'
                ),
                'projection_model': 'gazebo_custom',
                'pinhole_reference_width': 320.0,
                'pinhole_reference_height': 240.0,
                'filter_self_points': True,
            }],
        ),
    ])

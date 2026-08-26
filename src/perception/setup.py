# Copyright 2026 WangHR
# Licensed under the MIT License.

from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'marine_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wanghr',
    maintainer_email='wanghr@todo.todo',
    description=(
        'Camera, radar, and sonar perception and fusion for marine vehicles'
    ),
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'yolo_detector = '
            'marine_perception.nodes.yolo_detector_node:main',
            'lidar_camera_fusion = '
            'marine_perception.nodes.lidar_camera_fusion_node:main',
        ],
    },
)

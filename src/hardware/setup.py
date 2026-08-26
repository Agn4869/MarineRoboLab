# Copyright 2026 WangHR
# Licensed under the MIT License.

from setuptools import find_packages, setup


package_name = 'marine_hardware'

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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wanghr',
    maintainer_email='wanghr@todo.todo',
    description=(
        'Hardware calibration and Raspberry Pi adapters for marine vehicles'
    ),
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'keyboard_control = '
            'marine_hardware.nodes.keyboard_control_node:main',
        ],
    },
)

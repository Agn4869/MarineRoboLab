from setuptools import find_packages, setup

package_name = 'simulation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['numpy', 'setuptools'],
    zip_safe=True,
    maintainer='wanghr',
    maintainer_email='wanghr@todo.todo',
    description='Marine vehicle simulation core, sensors, and ROS nodes',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'legacy_waypoint_bridge = '
            'simulation.nodes.legacy_waypoint_bridge_node:main',
            's175_waypoint_demo = '
            'simulation.nodes.s175_waypoint_demo_node:main',
            'mqtt_legacy_bridge = '
            'simulation.nodes.mqtt_legacy_bridge_node:main',
            'mqtt_legacy_telemetry_reporter = '
            'simulation.nodes.mqtt_legacy_telemetry_reporter_node:main',
            'mqtt_legacy_control_receiver = '
            'simulation.nodes.mqtt_legacy_control_receiver_node:main',
        ],
    },
)

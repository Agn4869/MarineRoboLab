# Copyright 2026 WangHR
# Licensed under the MIT License.

from glob import glob
from pathlib import Path

from setuptools import find_packages, setup


package_name = 'marine_operator_ui'


def web_data_files():
    """Install every dependency-free browser asset below share/web."""
    groups = {}
    for path in Path('web').rglob('*'):
        if not path.is_file():
            continue
        destination = 'share/' + package_name + '/' + path.parent.as_posix()
        groups.setdefault(destination, []).append(path.as_posix())
    return sorted(groups.items())

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        (
            'share/' + package_name + '/examples',
            ['examples/demo_harbor.geojson'],
        ),
    ] + web_data_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wanghr',
    maintainer_email='wanghr@todo.todo',
    description='Minimal browser ground station for multiple marine vessels',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'operator_ui = marine_operator_ui.node:main',
            'operator_ui_demo = marine_operator_ui.demo_node:main',
        ],
    },
)

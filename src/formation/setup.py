# Copyright 2026 WangHR
# Licensed under the MIT License.

from setuptools import find_packages, setup


package_name = 'marine_formation'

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
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wanghr',
    maintainer_email='wanghr@todo.todo',
    description=(
        'Minimal leader-follower formation references for marine vessels'
    ),
    license='MIT',
    extras_require={'test': ['pytest']},
)

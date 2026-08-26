# Copyright 2026 WangHR
# Licensed under the MIT License.

"""Install the optional learning ROS 2 package."""

from setuptools import find_packages, setup


package_name = 'learning'


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['numpy', 'setuptools'],
    zip_safe=True,
    maintainer='wanghr',
    maintainer_email='wanghr@todo.todo',
    description=(
        'Optional learned vessel predictors and predictive controllers'
    ),
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [],
    },
)

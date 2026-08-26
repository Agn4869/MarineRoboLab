from glob import glob

from setuptools import find_packages, setup

package_name = 'rl'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (
            'share/' + package_name + '/configs/depth_actuator',
            glob('configs/depth_actuator/*.json'),
        ),
        (
            'share/' + package_name + '/configs/depth_reference',
            glob('configs/depth_reference/*.json'),
        ),
        (
            'share/' + package_name
            + '/configs/cooperative_data_collection',
            glob('configs/cooperative_data_collection/*.json'),
        ),
    ],
    install_requires=['numpy', 'setuptools'],
    zip_safe=True,
    maintainer='wanghr',
    maintainer_email='wanghr@todo.todo',
    description='Marine reinforcement-learning tasks and policy adapters',
    license='MIT',
    extras_require={
        'train': [
            'torch',
        ],
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'rl_compare_depth = '
            'marine_rl.evaluation.compare_depth_baselines:main',
            'rl_rscontrol_demo = '
            'marine_rl.evaluation.rscontrol_demo:main',
            'rl_train_rscontrol_td3 = '
            'marine_rl.train_rscontrol_td3:main',
        ],
    },
)

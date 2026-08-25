import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'mini_car'


def data_dir(sub):
    """Install every file in `sub` to share/mini_car/<sub>."""
    return (os.path.join('share', package_name, sub),
            [f for f in glob(os.path.join(sub, '*')) if os.path.isfile(f)])


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        data_dir('launch'),
        data_dir('description'),
        data_dir('worlds'),
        data_dir('config'),
        data_dir('hardware'),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='sachit',
    maintainer_email='info@sagedel.com',
    description='Lidar rover: Gazebo sim, CPU-trained collision avoidance, printable hardware.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'safety_wander = mini_car.safety_wander:main',
            'collect_data  = mini_car.collect_data:main',
            'drive_policy  = mini_car.drive_policy:main',
            'depth_guard   = mini_car.depth_guard:main',
            'train_policy  = mini_car.train_policy:main',
        ],
    },
)

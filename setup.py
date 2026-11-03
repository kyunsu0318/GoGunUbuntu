from setuptools import setup
from glob import glob
import os

package_name = 'gogun_obstacle_demo'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='GoGunUbuntu',
    maintainer_email='dev@example.com',
    description='ROS2 obstacle avoidance prototype',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'detector = gogun_obstacle_demo.detector:main',
            'planner = gogun_obstacle_demo.planner:main',
            'controller = gogun_obstacle_demo.controller:main',
        ],
    },
)

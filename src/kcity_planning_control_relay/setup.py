#!/usr/bin/env python3
"""Set up the kcity_planning_control_relay ROS 2 package."""

from glob import glob
import os

from setuptools import find_packages
from setuptools import setup


PACKAGE_NAME = 'kcity_planning_control_relay'


setup(
    name=PACKAGE_NAME,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            [os.path.join('resource', PACKAGE_NAME)],
        ),
        (os.path.join('share', PACKAGE_NAME), ['package.xml', 'README.md']),
        (
            os.path.join('share', PACKAGE_NAME, 'launch'),
            glob(os.path.join('launch', '*.launch.py')),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='kyunsu0318',
    maintainer_email='yunsuk0318@gmail.com',
    description=(
        'Relays the K-City motion-planning Trajectory to the Autoware control input.'
    ),
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'trajectory_relay = '
            'kcity_planning_control_relay.trajectory_relay:main',
        ],
    },
)

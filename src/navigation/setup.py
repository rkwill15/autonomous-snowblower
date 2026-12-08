import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'navigation'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='reese',
    maintainer_email='reese@wpi.edu',
    description='Navigation, SLAM, and autonomous sidewalk clearing for SnowBot',
    license='MIT',
    entry_points={
        'console_scripts': [
            'waypoint_follower = navigation.waypoint_follower:main',
        ],
    },
)

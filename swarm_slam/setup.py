from glob import glob
import os

from setuptools import setup

package_name = 'swarm_slam'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        # Marker file so `ros2 pkg` / ament can find this package
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Launch file, shared config files and RViz config are installed into share/swarm_slam/
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Muhammad Zahid',
    maintainer_email='student@bham.ac.uk',
    description='Per-robot slam_toolbox + Nav2 bringup for the Group 3 team simulator.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': ['odom_drift_tf = swarm_slam.odom_drift_tf:main',
                            'slam_metrics = swarm_slam.slam_metrics:main'],
    },
)

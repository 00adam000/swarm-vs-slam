import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'pheromone_grid'
share = os.path.join('share', package_name)

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # ament index marker so `ros2 pkg` can find this package
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        (share, ['package.xml', 'INTERFACE.md']),
        # -> share/pheromone_grid/launch/*.launch.py
        (os.path.join(share, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),
        # -> share/pheromone_grid/config/*.yaml
        (os.path.join(share, 'config'),
            glob(os.path.join('config', '*.yaml'))),
        # -> share/pheromone_grid/rviz/*.rviz
        (os.path.join(share, 'rviz'),
            glob(os.path.join('rviz', '*.rviz'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TODO Your Name',
    maintainer_email='you@example.com',
    description='Shared pheromone grid (explored + target trails), SLAM-pose '
                'deposits and hybrid SLAM/trail frontier exploration.',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'pheromone_grid_node = pheromone_grid.grid_node:main',
            'dummy_swarm_pub = pheromone_grid.dummy_swarm_pub:main',
            'hybrid_frontier_node = pheromone_grid.hybrid_frontier_node:main',
            'slam_trail_depositor = pheromone_grid.slam_trail_depositor:main',
        ],
    },
)

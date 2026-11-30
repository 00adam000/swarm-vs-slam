import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'pheromone_grid'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # ament index marker so `ros2 pkg` can find this package
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'INTERFACE.md']),
        # Parameter files -> share/pheromone_grid/config/
        (os.path.join('share', package_name, 'config'),
            glob(os.path.join('config', '*.yaml'))),
        # RViz configs -> share/pheromone_grid/rviz/
        (os.path.join('share', package_name, 'rviz'),
            glob(os.path.join('rviz', '*.rviz'))),
        # Launch files will be added here in Step 5.
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TODO Your Name',
    maintainer_email='you@example.com',
    description='Shared two-layer pheromone grid and hybrid SLAM/trail '
                'frontier coordination for swarm search-and-rescue.',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'pheromone_grid_node = pheromone_grid.grid_node:main',
            'dummy_swarm_pub = pheromone_grid.dummy_swarm_pub:main',
            'hybrid_frontier_node = pheromone_grid.hybrid_frontier_node:main',
        ],
    },
)
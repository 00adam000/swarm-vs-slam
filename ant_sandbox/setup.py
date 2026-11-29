from glob import glob

from setuptools import find_packages, setup

package_name = 'ant_sandbox'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/models', glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Adam',
    maintainer_email='axa2463@student.bham.ac.uk',
    description='Temporary test world, robot, drift node and stub pheromone grid',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'pheromone_stub = ant_sandbox.pheromone_stub:main',
            'odom_drift = ant_sandbox.odom_drift:main',
            'target_stub = ant_sandbox.target_stub:main',
            'clock_throttle = ant_sandbox.clock_throttle:main',
            'coverage_logger = ant_sandbox.coverage_logger:main',
        ],
    },
)

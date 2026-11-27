#glob finds files by pattern, used below to pick up every launch file
from glob import glob

#tools for describing a python package
from setuptools import find_packages, setup

#package name 
package_name = 'ant_controller'

setup(
    name=package_name,
    version='0.1.0',
    #find_packages picks up the ant_controller/ code folder
    packages=find_packages(exclude=['test']),
    #copies extra files into the install folder and creates empty "marker" file for the package.
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        #copies the launch files so 'ros2 launch ant_controller ant.launch.py' can find them
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Adam',
    maintainer_email='axa2463@student.bham.ac.uk',
    description='Ant controller for the map-less trail robots',
    license='Apache-2.0',
    #creates the command ant_node which calls the main func in ant_controller/ant_node.py
    entry_points={
        'console_scripts': [
            'ant_node = ant_controller.ant_node:main',
        ],
    },
)

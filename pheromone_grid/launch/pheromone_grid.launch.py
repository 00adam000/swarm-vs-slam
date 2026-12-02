"""Shared pheromone grid (+ optional RViz), as specified in INTERFACE.md.

Used by trail_swarm (setup 2) and slam_trail_swarm (setup 4). Robots send
deposits on /pheromone/deposit; the grid publishes /pheromone/explored and
/pheromone/target.

Examples (after sim.launch.py):
    ros2 launch pheromone_grid pheromone_grid.launch.py
    ros2 launch pheromone_grid pheromone_grid.launch.py launch_rviz:=true
    ros2 launch pheromone_grid pheromone_grid.launch.py use_sim_time:=false   # offline

num_robots is accepted so every pheromone_grid launch file takes the same
arguments, but the grid itself needs no robot list: it accepts deposits
from any robot.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _as_bool(text: str) -> bool:
    return text.strip().lower() in ('true', '1', 'yes')


def launch_setup(context):
    share = get_package_share_directory('pheromone_grid')
    use_sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
    explored_evap = float(
        LaunchConfiguration('explored_evaporation_rate').perform(context))
    target_evap = float(
        LaunchConfiguration('target_evaporation_rate').perform(context))
    launch_rviz = _as_bool(LaunchConfiguration('launch_rviz').perform(context))

    actions = [
        Node(
            package='pheromone_grid', executable='pheromone_grid_node',
            name='pheromone_grid_node', output='screen',
            parameters=[
                os.path.join(share, 'config', 'pheromone_params.yaml'),
                # Launch arguments override the YAML file.
                {'use_sim_time': use_sim_time,
                 'explored_evaporation_rate': explored_evap,
                 'target_evaporation_rate': target_evap},
            ]),
        LogInfo(msg=(f'[pheromone_grid] evaporation explored={explored_evap}/s '
                     f'target={target_evap}/s use_sim_time={use_sim_time}')),
    ]

    if launch_rviz:
        actions.append(Node(
            package='rviz2', executable='rviz2', name='pheromone_rviz',
            output='log',
            arguments=['-d', os.path.join(share, 'rviz', 'pheromone_view.rviz')],
            parameters=[{'use_sim_time': use_sim_time}]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('num_robots', default_value='3',
                              description='Accepted for a uniform command line; '
                                          'not used by the grid'),
        DeclareLaunchArgument('explored_evaporation_rate', default_value='0.0008',
                              description='Fraction lost per second'),
        DeclareLaunchArgument('target_evaporation_rate', default_value='0.0008',
                              description='Fraction lost per second'),
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])

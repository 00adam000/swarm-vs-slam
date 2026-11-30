"""Shared pheromone grid (+ optional RViz) for trail_swarm / slam_trail_swarm.

Example (after sim.launch.py):
    ros2 launch pheromone_grid pheromone_grid.launch.py num_robots:=5
    ros2 launch pheromone_grid pheromone_grid.launch.py launch_rviz:=true

robot_names is built from num_robots as ['robot_1', ..., 'robot_N'], so it
always matches the robots swarm_sim spawned with the same num_robots.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MAX_ROBOTS = 5


def _as_bool(text: str) -> bool:
    return text.strip().lower() in ('true', '1', 'yes')


def launch_setup(context):
    share = get_package_share_directory('pheromone_grid')
    use_sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
    num_robots = int(LaunchConfiguration('num_robots').perform(context))
    explore_decay = float(
        LaunchConfiguration('explore_decay_rate').perform(context))
    return_decay = float(
        LaunchConfiguration('return_decay_rate').perform(context))
    launch_rviz = _as_bool(LaunchConfiguration('launch_rviz').perform(context))
    if not 1 <= num_robots <= MAX_ROBOTS:
        raise RuntimeError(f'num_robots must be 1..{MAX_ROBOTS}, got {num_robots}')

    robot_names = [f'robot_{i}' for i in range(1, num_robots + 1)]

    actions = [
        Node(
            package='pheromone_grid', executable='pheromone_grid_node',
            name='pheromone_grid_node', output='screen',
            parameters=[
                os.path.join(share, 'config', 'pheromone_params.yaml'),
                # Launch arguments override the YAML file.
                {'use_sim_time': use_sim_time,
                 'robot_names': robot_names,
                 'explore_decay_rate': explore_decay,
                 'return_decay_rate': return_decay},
            ]),
        LogInfo(msg=(f'[pheromone_grid] robots={robot_names} '
                     f'explore_decay={explore_decay} return_decay={return_decay} '
                     f'use_sim_time={use_sim_time}')),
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
                              description='Robots robot_1..robot_N (1-5)'),
        DeclareLaunchArgument('explore_decay_rate', default_value='0.01',
                              description='Explore layer evaporation (1/s)'),
        DeclareLaunchArgument('return_decay_rate', default_value='0.005',
                              description='Return layer evaporation (1/s)'),
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])
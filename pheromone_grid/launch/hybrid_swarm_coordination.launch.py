"""Full slam_trail_swarm coordination stack (run after swarm_sim).

Starts:
    1. pheromone_grid.launch.py        shared explore/return pheromone grid
    2. robot_bringup.launch.py         slam_toolbox + Nav2 per robot
                                       (skip with launch_bringup:=false if a
                                       teammate's bringup is already running)
    3. hybrid_frontier_node x N        one per robot, private map + scent

Example:
    ros2 launch swarm_sim sim.launch.py setup:=slam_trail_swarm num_robots:=3 world:=maze_1
    ros2 launch pheromone_grid hybrid_swarm_coordination.launch.py num_robots:=3

Baseline without scent (frontier scoring ignores the pheromone, the grid
still runs):
    ros2 launch pheromone_grid hybrid_swarm_coordination.launch.py w_scent:=0.0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MAX_ROBOTS = 5


def _as_bool(text: str) -> bool:
    return text.strip().lower() in ('true', '1', 'yes')


def launch_setup(context):
    share = get_package_share_directory('pheromone_grid')
    launch_dir = os.path.join(share, 'launch')

    use_sim_time_s = LaunchConfiguration('use_sim_time').perform(context)
    num_robots_s = LaunchConfiguration('num_robots').perform(context)
    use_sim_time = _as_bool(use_sim_time_s)
    num_robots = int(num_robots_s)
    w_scent = float(LaunchConfiguration('w_scent').perform(context))
    launch_bringup = _as_bool(
        LaunchConfiguration('launch_bringup').perform(context))
    if not 1 <= num_robots <= MAX_ROBOTS:
        raise RuntimeError(f'num_robots must be 1..{MAX_ROBOTS}, got {num_robots}')

    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'pheromone_grid.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time_s,
            'num_robots': num_robots_s,
            'explore_decay_rate':
                LaunchConfiguration('explore_decay_rate').perform(context),
            'return_decay_rate':
                LaunchConfiguration('return_decay_rate').perform(context),
            'launch_rviz': LaunchConfiguration('launch_rviz').perform(context),
        }.items())]

    if launch_bringup:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(launch_dir, 'robot_bringup.launch.py')),
            launch_arguments={
                'use_sim_time': use_sim_time_s,
                'num_robots': num_robots_s,
                'lidar_range': LaunchConfiguration('lidar_range').perform(context),
                'max_linear_vel':
                    LaunchConfiguration('max_linear_vel').perform(context),
            }.items()))

    frontier_params = os.path.join(share, 'config',
                                   'hybrid_frontier_params.yaml')
    robots = [f'robot_{i}' for i in range(1, num_robots + 1)]
    for robot in robots:
        actions.append(Node(
            package='pheromone_grid', executable='hybrid_frontier_node',
            name='hybrid_frontier_node', namespace=robot, output='screen',
            parameters=[
                frontier_params,
                # Per-robot values override the shared YAML.
                {'use_sim_time': use_sim_time,
                 'robot_name': robot,
                 'w_scent': w_scent},
            ]))

    actions.append(LogInfo(msg=(
        f'[hybrid_swarm_coordination] robots={robots} w_scent={w_scent} '
        f'bringup={"on" if launch_bringup else "off (external)"}')))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('num_robots', default_value='3',
                              description='Robots robot_1..robot_N (1-5)'),
        DeclareLaunchArgument('w_scent', default_value='15.0',
                              description='Scent penalty weight (0.0 = baseline)'),
        DeclareLaunchArgument('explore_decay_rate', default_value='0.01'),
        DeclareLaunchArgument('return_decay_rate', default_value='0.005'),
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        DeclareLaunchArgument('launch_bringup', default_value='true',
                              description='Start slam_toolbox + Nav2 per robot'),
        DeclareLaunchArgument('lidar_range', default_value='3.5'),
        DeclareLaunchArgument('max_linear_vel', default_value='0.3',
                              description='Agreed max forward speed (m/s)'),
        OpaqueFunction(function=launch_setup),
    ])
"""Full slam_trail_swarm (setup 4) stack, run after swarm_sim.

Starts:
    1. pheromone_grid.launch.py      shared grid (/pheromone/deposit in,
                                     /pheromone/explored + /pheromone/target out)
    2. robot_bringup.launch.py       slam_toolbox + Nav2 per robot (stopgap;
                                     launch_bringup:=false if the SLAM
                                     owner's bringup is already running)
    3. per robot:
         slam_trail_depositor        deposits the explored trail from the
                                     robot's own SLAM pose (in nest)
         hybrid_frontier_node        picks frontiers from its private map,
                                     penalised by /pheromone/explored

Example:
    ros2 launch swarm_sim sim.launch.py setup:=slam_trail_swarm num_robots:=3 world:=maze_1
    ros2 launch pheromone_grid hybrid_swarm_coordination.launch.py num_robots:=3

Scent-off baseline (robots still deposit, frontier choice ignores scent):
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

    def arg(name: str) -> str:
        return LaunchConfiguration(name).perform(context)

    use_sim_time = _as_bool(arg('use_sim_time'))
    num_robots = int(arg('num_robots'))
    w_scent = float(arg('w_scent'))
    launch_bringup = _as_bool(arg('launch_bringup'))
    if not 1 <= num_robots <= MAX_ROBOTS:
        raise RuntimeError(f'num_robots must be 1..{MAX_ROBOTS}, got {num_robots}')

    actions = [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'pheromone_grid.launch.py')),
        launch_arguments={
            'use_sim_time': arg('use_sim_time'),
            'num_robots': arg('num_robots'),
            'explored_evaporation_rate': arg('explored_evaporation_rate'),
            'target_evaporation_rate': arg('target_evaporation_rate'),
            'launch_rviz': arg('launch_rviz'),
        }.items())]

    if launch_bringup:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(launch_dir, 'robot_bringup.launch.py')),
            launch_arguments={
                'use_sim_time': arg('use_sim_time'),
                'num_robots': arg('num_robots'),
                'lidar_range': arg('lidar_range'),
                'max_linear_vel': arg('max_linear_vel'),
                'max_angular_vel': arg('max_angular_vel'),
            }.items()))

    config = os.path.join(share, 'config')
    robots = [f'robot_{i}' for i in range(1, num_robots + 1)]
    for robot in robots:
        actions.append(Node(
            package='pheromone_grid', executable='slam_trail_depositor',
            name='slam_trail_depositor', namespace=robot, output='screen',
            parameters=[
                os.path.join(config, 'slam_trail_depositor_params.yaml'),
                {'use_sim_time': use_sim_time, 'robot_name': robot},
            ]))
        actions.append(Node(
            package='pheromone_grid', executable='hybrid_frontier_node',
            name='hybrid_frontier_node', namespace=robot, output='screen',
            parameters=[
                os.path.join(config, 'hybrid_frontier_params.yaml'),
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
        DeclareLaunchArgument('explored_evaporation_rate', default_value='0.0008'),
        DeclareLaunchArgument('target_evaporation_rate', default_value='0.0008'),
        DeclareLaunchArgument('launch_rviz', default_value='false'),
        DeclareLaunchArgument('launch_bringup', default_value='true',
                              description='Start slam_toolbox + Nav2 per robot'),
        DeclareLaunchArgument('lidar_range', default_value='3.5'),
        DeclareLaunchArgument('max_linear_vel', default_value='0.2',
                              description='Agreed max forward speed (m/s)'),
        DeclareLaunchArgument('max_angular_vel', default_value='1.0',
                              description='Agreed max turning speed (rad/s)'),
        OpaqueFunction(function=launch_setup),
    ])

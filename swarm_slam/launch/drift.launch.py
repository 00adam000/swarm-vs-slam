"""drift.launch.py - drifted odometry for the SLAM robots, the same model the swarm uses.

For each robot robot_1 .. robot_N (namespace robot_i) it starts:
    ant_sandbox/odom_drift   Adam's noise model: /robot_i/odom -> /robot_i/odom_drift
                             (same start pose, noise settings and seeds as Adam's maze.launch.py)
    swarm_slam/odom_drift_tf TF robot_i/odom_drift -> robot_i/odom for slam_toolbox and Nav2

Then start the SLAM side on the drifted odometry:
    ros2 launch swarm_slam slam_bringup.launch.py ... odom_frame:=odom_drift odom_topic:=odom_drift

Example (expensive robot, after sim.launch.py setup:=expensive):
    ros2 launch swarm_slam drift.launch.py num_robots:=1
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

MAX_ROBOTS = 5


def launch_setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    n = int(arg('num_robots'))
    if not 1 <= n <= MAX_ROBOTS:
        raise RuntimeError(f'num_robots must be 1..{MAX_ROBOTS}, got {n}')
    use_sim_time = arg('use_sim_time').lower() in ('true', '1', 'yes')
    seed = int(arg('seed'))

    # start poses from Ningyu's swarm_sim, made relative to the nest centre exactly as in
    # Adam's maze.launch.py, so odom_drift is in the nest frame the pheromone grid uses
    with open(os.path.join(get_package_share_directory('swarm_sim'), 'config', 'nest_poses.yaml')) as f:
        poses = yaml.safe_load(f)
    nest = poses['nest']['center']
    names = list(poses['robots'])[:n]

    actions = [LogInfo(msg=f'[swarm_slam drift] robots={names} noise_v={arg("noise_v")} '
                           f'noise_w={arg("noise_w")} heading_drift_per_m={arg("heading_drift_per_m")} '
                           f'seed={seed} (+k per robot)')]
    for k, name in enumerate(names):
        p = poses['robots'][name]
        actions.append(Node(
            package='ant_sandbox', executable='odom_drift', namespace=name, output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'start_x': float(p['x'] - nest[0]),
                'start_y': float(p['y'] - nest[1]),
                'start_yaw': float(p['yaw']),
                'noise_v': float(arg('noise_v')),
                'noise_w': float(arg('noise_w')),
                'heading_drift_per_m': float(arg('heading_drift_per_m')),
                'seed': seed + k,
            }]))
        actions.append(Node(
            package='swarm_slam', executable='odom_drift_tf', namespace=name, output='screen',
            parameters=[{'use_sim_time': use_sim_time}]))
    return actions


def generate_launch_description():
    # defaults are the same as Adam's maze.launch.py, so swarm and SLAM robots drift alike
    return LaunchDescription([
        DeclareLaunchArgument('num_robots', default_value='1', description='robot_1 .. robot_N (1-5)'),
        DeclareLaunchArgument('noise_v', default_value='0.05', description='speed noise (fraction)'),
        DeclareLaunchArgument('noise_w', default_value='0.05', description='turn-rate noise (fraction)'),
        DeclareLaunchArgument('heading_drift_per_m', default_value='0.0', description='rad/s per m/s'),
        DeclareLaunchArgument('seed', default_value='0', description='robot_k uses seed + k - 1'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])

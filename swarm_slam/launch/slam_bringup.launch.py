"""slam_bringup.launch.py - SLAM + Nav2 for robot_1 .. robot_N on the team simulator.

For EACH robot robot_i it starts, all in namespace robot_i:
    slam_toolbox (online async)  builds robot_i's OWN map on /robot_i/map and
                                 publishes TF robot_i/map -> robot_i/<odom_frame>
    controller_server            Regulated Pure Pursuit -> /robot_i/cmd_vel_nav
    planner_server               NavFn A* on robot_i's own map
    behavior_server              spin, backup, wait (recoveries) -> /robot_i/cmd_vel_nav
    velocity_smoother            caps speed (team limits) and publishes /robot_i/cmd_vel
    bt_navigator                 NavigateToPose action /robot_i/navigate_to_pose
    lifecycle_manager            configures + activates the six nodes above, in order

Odometry source (team decision: SLAM robots must finally use odom_drift):
    odom_frame:=odom        odom_topic:=odom         clean Gazebo odometry (default, for testing)
    odom_frame:=odom_drift  odom_topic:=odom_drift   drifted odometry (start swarm_slam drift.launch.py first)

It does NOT start: the simulator, any static TF (swarm_sim already publishes
world -> robot_i/map), odometry drift, metrics, or an explorer.

Example (after the simulator is running):
    ros2 launch swarm_slam slam_bringup.launch.py num_robots:=1 lidar_range:=12.0
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from swarm_slam.config_gen import nav2_params, robot_names, slam_params, write_yaml

GEN_DIR = '/tmp/swarm_slam'   # the generated per-robot parameter files go here
MAX_ROBOTS = 5                # swarm_sim has robot_1 .. robot_5

# Nav2 nodes: (package, executable, topic remappings). Each node is named after its executable.
# The controller and the behaviours publish on cmd_vel_nav; only the velocity smoother
# publishes the robot's real cmd_vel, so every command passes through the speed cap.
NAV2_NODES = [
    ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_velocity_smoother', 'velocity_smoother',
     [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
    ('nav2_bt_navigator', 'bt_navigator', []),
]


def _plain_name(label, value):
    """odom_frame / odom_topic must be a plain name inside the robot, e.g. odom or odom_drift."""
    if not value or value.startswith('/') or ' ' in value:
        raise RuntimeError(f'{label} must be a plain name like "odom" or "odom_drift", got "{value}"')
    return value


def launch_setup(context):
    # Read the launch arguments as real numbers / booleans / names.
    n = int(LaunchConfiguration('num_robots').perform(context))
    lidar_range = float(LaunchConfiguration('lidar_range').perform(context))
    max_vel = float(LaunchConfiguration('max_linear_vel').perform(context))
    max_turn = float(LaunchConfiguration('max_angular_vel').perform(context))
    odom_frame = _plain_name('odom_frame', LaunchConfiguration('odom_frame').perform(context).strip())
    odom_topic = _plain_name('odom_topic', LaunchConfiguration('odom_topic').perform(context).strip())
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() in ('true', '1', 'yes')

    if not 1 <= n <= MAX_ROBOTS:
        raise RuntimeError(f'num_robots must be 1..{MAX_ROBOTS}, got {n}')
    if lidar_range <= 0.0 or max_vel <= 0.0 or max_turn <= 0.0:
        raise RuntimeError('lidar_range, max_linear_vel and max_angular_vel must be greater than 0')

    config_dir = os.path.join(get_package_share_directory('swarm_slam'), 'config')
    names = robot_names(n)
    actions = [LogInfo(msg=f'[swarm_slam] robots={names} lidar_range={lidar_range} m '
                           f'max_linear_vel={max_vel} m/s max_angular_vel={max_turn} rad/s '
                           f'odom_frame=robot_N/{odom_frame} odom_topic=/robot_N/{odom_topic} '
                           f'use_sim_time={use_sim_time} params in {GEN_DIR}')]

    for name in names:
        # One parameter file per robot, made from the shared base files.
        slam_file = write_yaml(os.path.join(GEN_DIR, f'{name}_slam.yaml'),
                               slam_params(config_dir, name, lidar_range, odom_frame, use_sim_time))
        nav_file = write_yaml(os.path.join(GEN_DIR, f'{name}_nav2.yaml'),
                              nav2_params(config_dir, name, lidar_range, max_vel, max_turn,
                                          odom_frame, odom_topic, use_sim_time))

        # SLAM: this robot's own map. Waits for the lifecycle_manager to activate it.
        actions.append(Node(
            package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
            namespace=name, output='screen', parameters=[slam_file]))

        # Nav2 nodes for this robot.
        for pkg, exe, remaps in NAV2_NODES:
            actions.append(Node(
                package=pkg, executable=exe, name=exe, namespace=name, output='screen',
                parameters=[nav_file], remappings=remaps))

        # One lifecycle manager per robot: brings up slam_toolbox, then the Nav2 nodes.
        actions.append(Node(
            package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager',
            namespace=name, output='screen', parameters=[nav_file]))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_robots', default_value='1',
                              description='number of robots, robot_1 .. robot_N (1-5)'),
        DeclareLaunchArgument('lidar_range', default_value='3.5',
                              description='lidar max range in m (cheap 3.5, expensive 12.0)'),
        DeclareLaunchArgument('max_linear_vel', default_value='0.2',
                              description='top forward speed in m/s (team limit, same as the ants)'),
        DeclareLaunchArgument('max_angular_vel', default_value='1.0',
                              description='top turning speed in rad/s (team limit, same as the ants)'),
        DeclareLaunchArgument('odom_frame', default_value='odom',
                              description='odometry frame inside each robot: odom (clean) or odom_drift'),
        DeclareLaunchArgument('odom_topic', default_value='odom',
                              description='odometry topic inside each namespace: odom (clean) or odom_drift'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='use /clock from the simulator'),
        OpaqueFunction(function=launch_setup),
    ])

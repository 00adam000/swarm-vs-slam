"""Per-robot SLAM (slam_toolbox) + Nav2 bringup for the SLAM setups.

swarm_sim starts Gazebo, the bridges and TF, but NOT slam_toolbox or Nav2.
This launch adds them for robot_1..robot_{num_robots}, using the frames
and topics from the swarm_sim handover:

    slam_toolbox  map_frame robot_i/map, odom_frame robot_i/odom,
                  base_frame robot_i/base_link, scan /robot_i/scan
                  -> publishes /robot_i/map (TRANSIENT_LOCAL) and the
                     robot_i/map -> robot_i/odom TF
    Nav2          planner, controller (Regulated Pure Pursuit), behaviours,
                  bt_navigator -> /robot_i/navigate_to_pose, /robot_i/cmd_vel

Every robot uses only its own map: maps are never merged.

Shared by all SLAM setups, so they use identical SLAM/Nav2 settings:
    slam_trail_swarm / slam_swarm:  num_robots:=3|5            (lidar 3.5 m)
    expensive:                      num_robots:=1 lidar_range:=12.0

Why Nav2 nodes are started here directly: nav2_bringup's
navigation_launch.py remaps /tf to the robot's namespace, but swarm_sim
publishes every robot's TF on the global /tf and /tf_static.

Speed limits default to the ant controller's 0.2 m/s and 1.0 rad/s
(INTERFACE.md: every setup must use the same limits).

NOTE: this is a stopgap until the SLAM owner's bringup exists. It still uses
swarm_sim's Gazebo odometry TF; INTERFACE.md requires slam_toolbox to use
odometry built from /robot_N/odom_drift, which is the SLAM owner's part.

Example (after sim.launch.py):
    ros2 launch pheromone_grid robot_bringup.launch.py num_robots:=3
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo,
                            OpaqueFunction, RegisterEventHandler)
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

MAX_ROBOTS = 5
NAV2_NODES = [
    # (package, executable, node name)
    ('nav2_controller', 'controller_server', 'controller_server'),
    ('nav2_planner', 'planner_server', 'planner_server'),
    ('nav2_behaviors', 'behavior_server', 'behavior_server'),
    ('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
]


def _as_bool(text: str) -> bool:
    return text.strip().lower() in ('true', '1', 'yes')


def _write_nav2_params(template: str, robot: str, use_sim_time: bool,
                       lidar_range: float, max_lin_vel: float,
                       max_ang_vel: float) -> str:
    """Fill in the Nav2 template for one robot and save it to a temp file."""
    text = (template
            .replace('ROBOT_NS', robot)
            .replace('USE_SIM_TIME', 'true' if use_sim_time else 'false')
            .replace('LIDAR_RANGE', f'{lidar_range:.2f}')
            .replace('MAX_LIN_VEL', f'{max_lin_vel:.3f}')
            .replace('MAX_ANG_VEL', f'{max_ang_vel:.3f}'))
    fd, path = tempfile.mkstemp(prefix=f'pheromone_grid_nav2_{robot}_',
                                suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write(text)
    return path


def _slam_actions(robot: str, use_sim_time: bool, lidar_range: float):
    """slam_toolbox (a lifecycle node in Jazzy) + configure/activate events."""
    slam = LifecycleNode(
        package='slam_toolbox', executable='async_slam_toolbox_node',
        name='slam_toolbox', namespace=robot, output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'use_lifecycle_manager': False,
            'mode': 'mapping',
            # Frames and topics from the swarm_sim handover.
            'map_frame': f'{robot}/map',
            'odom_frame': f'{robot}/odom',
            'base_frame': f'{robot}/base_link',
            'scan_topic': f'/{robot}/scan',
            'map_name': f'/{robot}/map',
            # Mapping settings (same for every robot and every setup).
            'resolution': 0.05,
            'max_laser_range': lidar_range,
            'map_update_interval': 1.0,
            'transform_publish_period': 0.02,
            'transform_timeout': 0.2,
            'tf_buffer_duration': 30.0,
            'minimum_time_interval': 0.5,
            'minimum_travel_distance': 0.2,
            'minimum_travel_heading': 0.2,
            'throttle_scans': 1,
            'use_scan_matching': True,
            'do_loop_closing': True,
            'stack_size_to_use': 40000000,
        }],
        # Safety net in case map_name is ignored: never publish on /map.
        remappings=[('/map', f'/{robot}/map'),
                    ('/map_metadata', f'/{robot}/map_metadata')])

    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam),
        transition_id=Transition.TRANSITION_CONFIGURE))
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring',
        goal_state='inactive',
        entities=[
            LogInfo(msg=f'[robot_bringup] activating {robot}/slam_toolbox'),
            EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_action(slam),
                transition_id=Transition.TRANSITION_ACTIVATE)),
        ]))
    return [slam, activate, configure]


def _nav2_actions(robot: str, params_file: str, use_sim_time: bool):
    """Nav2 servers + lifecycle manager in the robot's namespace."""
    actions = [
        Node(package=pkg, executable=exe, name=name, namespace=robot,
             output='screen', parameters=[params_file])
        for pkg, exe, name in NAV2_NODES
    ]
    actions.append(Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_navigation', namespace=robot,
        output='screen', parameters=[params_file]))
    return actions


def launch_setup(context):
    use_sim_time = _as_bool(LaunchConfiguration('use_sim_time').perform(context))
    num_robots = int(LaunchConfiguration('num_robots').perform(context))
    lidar_range = float(LaunchConfiguration('lidar_range').perform(context))
    max_lin_vel = float(LaunchConfiguration('max_linear_vel').perform(context))
    max_ang_vel = float(LaunchConfiguration('max_angular_vel').perform(context))
    if not 1 <= num_robots <= MAX_ROBOTS:
        raise RuntimeError(f'num_robots must be 1..{MAX_ROBOTS}, got {num_robots}')

    template_path = os.path.join(get_package_share_directory('pheromone_grid'),
                                 'config', 'nav2_params_template.yaml')
    with open(template_path) as f:
        template = f.read()

    actions = []
    robots = [f'robot_{i}' for i in range(1, num_robots + 1)]
    for robot in robots:
        params_file = _write_nav2_params(template, robot, use_sim_time,
                                         lidar_range, max_lin_vel,
                                         max_ang_vel)
        actions += _slam_actions(robot, use_sim_time, lidar_range)
        actions += _nav2_actions(robot, params_file, use_sim_time)

    actions.append(LogInfo(msg=(
        f'[robot_bringup] SLAM + Nav2 for {robots}: lidar_range={lidar_range} m, '
        f'max_linear_vel={max_lin_vel} m/s, max_angular_vel={max_ang_vel} rad/s, '
        f'use_sim_time={use_sim_time}')))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('num_robots', default_value='3',
                              description='Robots robot_1..robot_N (1-5)'),
        DeclareLaunchArgument('lidar_range', default_value='3.5',
                              description='3.5 cheap, 12.0 expensive'),
        DeclareLaunchArgument('max_linear_vel', default_value='0.2',
                              description='Agreed max forward speed (m/s)'),
        DeclareLaunchArgument('max_angular_vel', default_value='1.0',
                              description='Agreed max turning speed (rad/s)'),
        OpaqueFunction(function=launch_setup),
    ])

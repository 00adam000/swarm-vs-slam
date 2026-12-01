"""Main simulation launch.

Example:
  ros2 launch swarm_sim sim.launch.py setup:=trail_swarm num_robots:=5 world:=maze_2

Arguments:
  setup       expensive | trail_swarm | slam_swarm | slam_trail_swarm
  num_robots  3 or 5 for swarms (forced to 1 for 'expensive')
  world       maze_1 | maze_2 | maze_3
  target_x/y  casualty marker position; empty = default for that maze
  headless    true = no Gazebo GUI (for batch experiments)

What it starts:
  - Gazebo Harmonic with the chosen maze
  - for each robot_i: robot_state_publisher, spawn, and a static TF
        world -> robot_i/odom   (trail_swarm: no SLAM)
        world -> robot_i/map    (any setup with SLAM; slam_toolbox then publishes map -> odom)
  - one ros_gz_bridge for all robots (+ /clock)
  - static TFs world -> nest and world -> target
"""
import os

import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SETUPS = ('expensive', 'trail_swarm', 'slam_swarm', 'slam_trail_swarm')


def load_yaml(pkg, name):
    with open(os.path.join(pkg, 'config', name)) as f:
        return yaml.safe_load(f)


def static_tf(name, x, y, yaw, parent, child):
    return Node(
        package='tf2_ros', executable='static_transform_publisher', name=name,
        arguments=['--x', str(x), '--y', str(y), '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', str(yaw),
                   '--frame-id', parent, '--child-frame-id', child],
        parameters=[{'use_sim_time': True}])


def launch_setup(context):
    pkg = get_package_share_directory('swarm_sim')
    setup = LaunchConfiguration('setup').perform(context)
    world = LaunchConfiguration('world').perform(context)
    num = int(LaunchConfiguration('num_robots').perform(context))
    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    tx = LaunchConfiguration('target_x').perform(context)
    ty = LaunchConfiguration('target_y').perform(context)

    if setup not in SETUPS:
        raise RuntimeError(f"setup must be one of {SETUPS}, got '{setup}'")
    nest = load_yaml(pkg, 'nest_poses.yaml')
    bounds = load_yaml(pkg, 'maze_bounds.yaml')
    types = load_yaml(pkg, 'robot_types.yaml')
    if world not in bounds:
        raise RuntimeError(f"world must be one of {list(bounds)}, got '{world}'")

    if setup == 'expensive':
        num, rtype = 1, 'expensive'
    else:
        rtype = 'cheap'
        if not 1 <= num <= len(nest['robots']):
            raise RuntimeError(f'num_robots must be 1..{len(nest["robots"])}')
    uses_slam = setup != 'trail_swarm'
    start_frame = 'map' if uses_slam else 'odom'
    lidar_range = types[rtype]['lidar_range']
    tx = float(tx) if tx else bounds[world]['default_target'][0]
    ty = float(ty) if ty else bounds[world]['default_target'][1]

    actions = []

    # 1. Gazebo
    gz_flags = '-r -s --headless-rendering ' if headless else '-r '
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_flags + os.path.join(pkg, 'worlds', f'{world}.sdf'),
                          'on_exit_shutdown': 'true'}.items()))

    # 2. Robots
    bridge_args = ['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']
    bridge_remaps = []
    xacro_file = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')
    names = list(nest['robots'])[:num]
    for name in names:
        p = nest['robots'][name]
        desc = xacro.process_file(
            xacro_file, mappings={'ns': name, 'lidar_range': str(lidar_range)}).toxml()

        actions.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            namespace=name, output='screen',
            parameters=[{'robot_description': desc, 'frame_prefix': f'{name}/',
                         'use_sim_time': True}]))

        actions.append(Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-world', world, '-name', name,
                       '-topic', f'/{name}/robot_description',
                       '-x', str(p['x']), '-y', str(p['y']), '-z', '0.06',
                       '-Y', str(p['yaw'])]))

        bridge_args += [
            f'/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'/{name}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/{name}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            f'/{name}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            f'/{name}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ]
        bridge_remaps.append((f'/{name}/tf', '/tf'))  # odom -> base_link goes on global /tf

        # 3. Known start pose: world -> robot_i/odom (or /map when SLAM is used)
        actions.append(static_tf(f'world_to_{name}', p['x'], p['y'], p['yaw'],
                                 'world', f'{name}/{start_frame}'))

    actions.append(Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
        output='screen', arguments=bridge_args, remappings=bridge_remaps,
        parameters=[{'use_sim_time': True}]))

    # 4. Nest and target
    (nx, ny) = nest['nest']['center']
    actions.append(static_tf('world_to_nest', nx, ny, 0.0, 'world', 'nest'))
    actions.append(static_tf('world_to_target', tx, ty, 0.0, 'world', 'target'))
    target_sdf = (
        '<sdf version="1.9"><model name="casualty_marker"><static>true</static>'
        '<link name="link"><visual name="v"><geometry><cylinder>'
        '<radius>0.3</radius><length>0.01</length></cylinder></geometry>'
        '<material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse>'
        '</material></visual></link></model></sdf>')
    actions.append(Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-world', world, '-name', 'casualty_marker', '-string', target_sdf,
                   '-x', str(tx), '-y', str(ty), '-z', '0.005']))

    print(f'[swarm_sim] setup={setup} robots={names} lidar={lidar_range} m '
          f'world={world} target=({tx}, {ty}) start TF: world -> robot_i/{start_frame}')
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('setup', default_value='trail_swarm', description=' | '.join(SETUPS)),
        DeclareLaunchArgument('num_robots', default_value='3'),
        DeclareLaunchArgument('world', default_value='maze_1'),
        DeclareLaunchArgument('target_x', default_value=''),
        DeclareLaunchArgument('target_y', default_value=''),
        DeclareLaunchArgument('headless', default_value='false'),
        OpaqueFunction(function=launch_setup),
    ])

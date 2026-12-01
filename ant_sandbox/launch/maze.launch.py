#tools for finding package folders, reading her yaml files, launch options, including her launch file, and ROS nodes
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


#helper to read value of a launch option as text
def arg(context, name):
    return LaunchConfiguration(name).perform(context)


#reads one of the config files from Ningyu's swarm_sim package
def sim_config(name):
    share = get_package_share_directory('swarm_sim')
    with open(os.path.join(share, 'config', name)) as f:
        return yaml.safe_load(f)


#runs a shell loop inside the launch, used for the Gazebo service calls that have to wait until the world or robot exists
def shell(name, script):
    return ExecuteProcess(cmd=['bash', '-c', script], name=name, output='screen')


#target position in the world frame, her default for that maze unless target_x and target_y are given
def target_pos(context):
    default = sim_config('maze_bounds.yaml')[arg(context, 'world')]['default_target']
    tx, ty = arg(context, 'target_x'), arg(context, 'target_y')
    return (float(tx) if tx else default[0]), (float(ty) if ty else default[1])


##starts her world and robots, then swaps her raw clock for the throttled one and sets the physics step
def start_sim(context):
    world = arg(context, 'world')
    tx, ty = target_pos(context)
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('swarm_sim'), 'launch', 'sim.launch.py')),
        launch_arguments={
            #the map-less trail robots are the cheap ones with the 3.5 m lidar
            'setup': 'trail_swarm',
            'num_robots': arg(context, 'num_robots'),
            'world': world,
            'headless': arg(context, 'headless'),
            'target_x': str(tx),
            'target_y': str(ty),
        }.items(),
    )
    #her bridge node is called gz_bridge and sends Gazebos clock straight to /clock, this rule only applies to that node and moves it to /clock_raw so only the throttle reads the 250 messages a second
    sim_group = GroupAction([SetRemap('gz_bridge:/clock', '/clock_raw'), sim])
    #passes the clock on to /clock 100 times per sim second, same as in the sandbox
    clock_throttle = Node(
        package='ant_sandbox',
        executable='clock_throttle',
        output='screen',
    )
    #her worlds step physics every 1ms, this asks Gazebo for a 4ms step once the world is up so 3 to 5 robots still run near real time, at 0.2 m/s a robot moves under 1mm per step so driving is unchanged
    step = float(arg(context, 'physics_step'))
    physics = shell('set_physics', (
        f'until gz service -s /world/{world}/set_physics --reqtype gz.msgs.Physics '
        f'--reptype gz.msgs.Boolean --timeout 2000 '
        f'--req "max_step_size: {step}, real_time_factor: 1.0" | grep -q "data: true"; '
        f'do sleep 1; done; echo "physics step set to {step} s"'))
    return [sim_group, clock_throttle, physics]


#starts my helpers for one robot that her launch already spawned
def robot_helpers(context, name, pose, nest, seed, target):
    world = arg(context, 'world')
    #her robots have no pose publisher, so one is added to the running robot through Gazebos entity/system/add service without editing her model, added this way it publishes on /world/maze_N/model/robot_N/pose
    gz_pose = f'/world/{world}/model/{name}/pose'
    plugin = ('entity: {id: $ID}, plugins: {name: \\"gz::sim::systems::PosePublisher\\", '
              'filename: \\"gz-sim-pose-publisher-system\\", innerxml: \\"<publish_link_pose>false</publish_link_pose>'
              '<publish_model_pose>true</publish_model_pose><use_pose_vector_msg>false</use_pose_vector_msg>'
              '<update_frequency>20</update_frequency>\\"}')
    #the service only takes the robots entity number not its name, so it waits until gz model can find the spawned robot and reads its number
    #then adds the plugin and tries again until the pose topic really has a publisher (the bridge subscribing alone already makes the topic show up)
    add_pose = shell(f'{name}_pose_publisher', (
        f'until ID=$(gz model -m {name} 2>/dev/null | grep -oP "Model: \\[\\K[0-9]+"); do sleep 1; done; '
        f'until gz topic -i -t {gz_pose} | grep -q "^Publishers"; do '
        f'gz service -s /world/{world}/entity/system/add --reqtype gz.msgs.EntityPlugin_V '
        f'--reptype gz.msgs.Boolean --timeout 2000 --req "{plugin}" > /dev/null; sleep 2; done; '
        f'echo "{name} ground truth pose publisher added"'))
    #bridges the simulators true pose to /ground_truth/robot_N, only the target sensor stub and logging read it
    ground_truth = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name=f'{name}_ground_truth_bridge',
        arguments=[f'{gz_pose}@geometry_msgs/msg/PoseStamped[gz.msgs.Pose'],
        remappings=[(gz_pose, f'/ground_truth/{name}')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )
    #drift node starts at the robots spawn pose taken relative to her nest centre, so odom_drift is in the nest frame the grid uses (her nest is not rotated so the yaw stays the same)
    drift = Node(
        package='ant_sandbox',
        executable='odom_drift',
        namespace=name,
        parameters=[{
            'use_sim_time': True,
            'start_x': pose['x'] - nest[0],
            'start_y': pose['y'] - nest[1],
            'start_yaw': float(pose['yaw']),
            'noise_v': float(arg(context, 'noise_v')),
            'noise_w': float(arg(context, 'noise_w')),
            'heading_drift_per_m': float(arg(context, 'heading_drift_per_m')),
            'seed': seed,
        }],
        output='screen',
    )
    #stand-in target sensor, her casualty marker is a 0.3m radius disc and her lidar sits right above the robots centre so there is no offset
    target_sensor = Node(
        package='ant_sandbox',
        executable='target_stub',
        namespace=name,
        parameters=[{
            'use_sim_time': True,
            'target_x': target[0],
            'target_y': target[1],
            'target_radius': 0.3,
            'lidar_offset': 0.0,
            'detect_range': float(arg(context, 'detect_range')),
        }],
        output='screen',
    )
    return [add_pose, ground_truth, drift, target_sensor]


#one set of helpers per robot, using her names and start poses from nest_poses.yaml
def start_helpers(context):
    count = int(arg(context, 'num_robots'))
    #her launch spawns robot_1 to robot_5 at most
    if not 1 <= count <= 5:
        raise RuntimeError(f'num_robots must be 1 to 5, got {count}')
    poses = sim_config('nest_poses.yaml')
    nest = poses['nest']['center']
    target = target_pos(context)
    seed = int(arg(context, 'seed'))
    actions = []
    for k, name in enumerate(list(poses['robots'])[:count]):
        #seed + k gives every robot its own drift
        actions += robot_helpers(context, name, poses['robots'][name], nest, seed + k, target)
    return actions


#Zayan's pheromone grid node, started directly so the origin can be set, its bottom left corner is the maze corner written in the nest frame so it covers the whole 20 x 20 m maze
def start_pheromone(context):
    nest = sim_config('nest_poses.yaml')['nest']['center']
    bounds = sim_config('maze_bounds.yaml')[arg(context, 'world')]
    evaporation = float(arg(context, 'evaporation_rate'))
    #extra floor added on every side so drifted deposits just past the outer walls are kept and not dropped
    margin = float(arg(context, 'grid_margin'))
    #for her mazes with a 1m margin this is (-10 + 8.5 - 1, -10 + 8.2 - 1) = (-2.5, -2.8) m and 22 x 22 m (88 x 88 cells)
    return [Node(
        package='pheromone_grid',
        executable='pheromone_grid_node',
        name='pheromone_grid_node',
        parameters=[{
            'use_sim_time': True,
            'grid_frame': 'nest',
            'origin_x': bounds['x_min'] - nest[0] - margin,
            'origin_y': bounds['y_min'] - nest[1] - margin,
            'width_m': bounds['x_max'] - bounds['x_min'] + 2.0 * margin,
            'height_m': bounds['y_max'] - bounds['y_min'] + 2.0 * margin,
            #his node has one evaporation rate per trail, both get our single evaporation_rate option
            'explored_evaporation_rate': evaporation,
            'target_evaporation_rate': evaporation,
        }],
        output='screen',
    )]


def generate_launch_description():
    #launch options and their defaults
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        #her mazes: maze_1, maze_2 or maze_3
        DeclareLaunchArgument('world', default_value='maze_1'),
        DeclareLaunchArgument('num_robots', default_value='3'),
        #target in metres in the world frame, empty uses her default for the maze (8, 8)
        DeclareLaunchArgument('target_x', default_value=''),
        DeclareLaunchArgument('target_y', default_value=''),
        DeclareLaunchArgument('detect_range', default_value='1.5'),
        DeclareLaunchArgument('noise_v', default_value='0.05'),
        DeclareLaunchArgument('noise_w', default_value='0.05'),
        DeclareLaunchArgument('heading_drift_per_m', default_value='0.0'),
        DeclareLaunchArgument('seed', default_value='0'),
        #scent fades by this fraction per second, 0.0008 halves it in about 14 minutes so the robots still smell the first corridors when the far ones are being searched, it gave more coverage than 0.005 in the maze_1 tests
        DeclareLaunchArgument('evaporation_rate', default_value='0.0008'),
        #metres of grid added outside the maze on every side
        DeclareLaunchArgument('grid_margin', default_value='1.0'),
        #physics step in seconds set through Gazebos set_physics service
        DeclareLaunchArgument('physics_step', default_value='0.004'),
        #these functions are ran at launch time since they need the real values
        OpaqueFunction(function=start_sim),
        OpaqueFunction(function=start_helpers),
        OpaqueFunction(function=start_pheromone),
    ])

#import tools for finding package folders, launch options, and ROS nodes
#math for placing the robots on a circle
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

#helper to read value of a launch option as text
def arg(context, name):
    return LaunchConfiguration(name).perform(context)

##start the simulator
def start_gazebo(context):
    #find world file 
    share = get_package_share_directory('ant_sandbox')
    world = os.path.join(share, 'worlds', arg(context, 'world'))
    #configure Gazebo start settings
    if arg(context, 'headless').lower() == 'true':
        gz_args = f'-s -r --headless-rendering {world}'
    else:
        gz_args = f'-r {world}'
    #starts Gazebo using launch file and shuts it down when gazebo is closed
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
    )
    #bridges simulation clock into ROS so all nodes use simulated time
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='clock_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        #the raw clock goes to /clock_raw and only the throttle below reads it
        remappings=[('/clock', '/clock_raw')],
        output='screen',
    )
    #passes the clock on to /clock 100 times per sim second, it runs on wall time itself so it doesnt listen to its own output
    clock_throttle = Node(
        package='ant_sandbox',
        executable='clock_throttle',
        output='screen',
    )
    return [gz_sim, clock_bridge, clock_throttle]

#spawns a robot and starts its helpers
def spawn_robot(context, name, index, x, y, yaw, seed):
    share = get_package_share_directory('ant_sandbox')
    
    #uses find and replace to put real name and lidar range into template
    with open(os.path.join(share, 'models', 'ant_robot.sdf.template')) as f:
        sdf = f.read()
    sdf = sdf.replace('ROBOT_NAME', name).replace('LIDAR_RANGE', arg(context, 'lidar_range'))
    #each robot gets its own visibility bit (robot_1 bit 1, robot_2 bit 2...), its shell carries that bit and its lidar ignores it, so robots see each others shells but never their own
    flag = 1 << index
    sdf = sdf.replace('LIDAR_MASK', str(0xFFFFFFFF ^ flag)).replace('SHELL_FLAG', str(flag))

    #creates robot from above text at the start pose using Gazebo
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-string', sdf, '-name', name,
                    #robot starts 1cm above the floor so it doesnt get stuck on ground
                   '-x', str(x), '-y', str(y), '-z', '0.01', '-Y', str(yaw)],
        output='screen',
    )
    # bridge between ROS and Gazebo (commands in, odometry and lidar out)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name=f'{name}_bridge',
        arguments=[
            f'/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'/{name}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'/{name}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )
    #starts drift node with same start pose as the robot + the drift settings
    drift = Node(
        package='ant_sandbox',
        executable='odom_drift',
        namespace=name,
        parameters=[{
            'use_sim_time': True,
            'start_x': x,
            'start_y': y,
            'start_yaw': yaw,
            'noise_v': float(arg(context, 'noise_v')),
            'noise_w': float(arg(context, 'noise_w')),
            'heading_drift_per_m': float(arg(context, 'heading_drift_per_m')),
            'seed': seed,
        }],
        output='screen',
    )
    #bridges the simulators true pose to /ground_truth/robot_N, only the target sensor stub and logging read it
    ground_truth = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name=f'{name}_ground_truth_bridge',
        arguments=[f'/model/{name}/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose'],
        remappings=[(f'/model/{name}/pose', f'/ground_truth/{name}')],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )
    #stand-in target sensor for this robot, publishes /robot_N/target_detected
    target_sensor = Node(
        package='ant_sandbox',
        executable='target_stub',
        namespace=name,
        parameters=[{
            'use_sim_time': True,
            'target_x': float(arg(context, 'target_x')),
            'target_y': float(arg(context, 'target_y')),
            'detect_range': float(arg(context, 'detect_range')),
        }],
        output='screen',
    )
    return [spawn, bridge, drift, ground_truth, target_sensor]

#works out every robots name and start pose, then spawns each one
def spawn_robots(context):
    count = int(arg(context, 'num_robots'))
    #the interface only defines robot_1 to robot_5
    if not 1 <= count <= 5:
        raise RuntimeError(f'num_robots must be 1 to 5, got {count}')
    x = float(arg(context, 'x'))
    y = float(arg(context, 'y'))
    yaw = float(arg(context, 'yaw'))
    seed = int(arg(context, 'seed'))
    #one robot keeps the exact pose and name given, so single robot tests work as before
    if count == 1:
        return spawn_robot(context, arg(context, 'robot_name'), 1, x, y, yaw, seed)
    radius = float(arg(context, 'start_radius'))
    actions = []
    for k in range(count):
        #robots spread evenly on a circle around the nest centre (x, y), each facing straight outwards so they head off in different directions
        angle = yaw + 2.0 * math.pi * k / count
        #seed + k gives every robot its own drift, so they dont all drift the same way
        actions += spawn_robot(context, f'robot_{k + 1}', k + 1,
                               x + radius * math.cos(angle), y + radius * math.sin(angle),
                               math.atan2(math.sin(angle), math.cos(angle)), seed + k)
    return actions

#places the target in the world at target_x, target_y
def spawn_target(context):
    share = get_package_share_directory('ant_sandbox')
    with open(os.path.join(share, 'models', 'target.sdf')) as f:
        sdf = f.read()
    return [Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-string', sdf, '-name', 'target',
                   '-x', arg(context, 'target_x'), '-y', arg(context, 'target_y'), '-z', '0.0'],
        output='screen',
    )]

#the stub pheromone grid node which has no namespace since theres only one
def start_pheromone(context):
    return [Node(
        package='ant_sandbox',
        executable='pheromone_stub',
        parameters=[{
            'use_sim_time': True,
            'evaporation_rate': float(arg(context, 'evaporation_rate')),
        }],
        output='screen',
    )]


def generate_launch_description():
    # launch options and their defaults
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        #world file from the worlds folder, tuning_arena.sdf is the 20 x 20 m arena for tuning the swarm
        DeclareLaunchArgument('world', default_value='test_world.sdf'),
        DeclareLaunchArgument('robot_name', default_value='robot_1'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('lidar_range', default_value='3.5'),
        DeclareLaunchArgument('noise_v', default_value='0.05'),
        DeclareLaunchArgument('noise_w', default_value='0.05'),
        DeclareLaunchArgument('heading_drift_per_m', default_value='0.0'),
        DeclareLaunchArgument('seed', default_value='0'),
        #target position in metres, behind the wall west of the nest by default so the robot has to go around to see it
        DeclareLaunchArgument('target_x', default_value='-3.5'),
        DeclareLaunchArgument('target_y', default_value='3.5'),
        DeclareLaunchArgument('detect_range', default_value='1.5'),
        #how many robots (1 to 5), with more than one x and y are the centre of a 0.5m circle they start on and robot_name is ignored
        DeclareLaunchArgument('num_robots', default_value='3'),
        #distance in metres from the nest centre to each robots start point, 0.5 m keeps 5 robots about 0.6 m apart so their 0.33 m wide bodies never touch
        DeclareLaunchArgument('start_radius', default_value='0.5'),
        #fraction of scent lost per second, passed to the stub grid so tuning runs can change it
        DeclareLaunchArgument('evaporation_rate', default_value='0.005'),
        #these functions are ran at launch time not when file is first read since they need real values
        OpaqueFunction(function=start_gazebo),
        OpaqueFunction(function=spawn_robots),
        OpaqueFunction(function=spawn_target),
        #start phermone stub
        OpaqueFunction(function=start_pheromone),
    ])

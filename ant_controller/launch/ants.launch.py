#tools for finding the package, launch options, including another launch file, and running code at launch time
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


#starts one ant controller per robot by reusing ant.launch.py, robot_k gets seed + k - 1 so every robot wanders differently
def start_ants(context):
    count = int(LaunchConfiguration('num_robots').perform(context))
    #same 1 to 5 limit as the simulation launch
    if not 1 <= count <= 5:
        raise RuntimeError(f'num_robots must be 1 to 5, got {count}')
    seed = int(LaunchConfiguration('seed').perform(context))
    #full path to the one robot launch file inside the installed package
    single = os.path.join(get_package_share_directory('ant_controller'), 'launch', 'ant.launch.py')
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(single),
            launch_arguments={
                'robot_name': f'robot_{k + 1}',
                'use_sim_time': LaunchConfiguration('use_sim_time').perform(context),
                'seed': str(seed + k),
                #every robot in a run uses the same scent settings
                'deposit_amount': LaunchConfiguration('deposit_amount').perform(context),
                'scent_gain': LaunchConfiguration('scent_gain').perform(context),
                'wander_turn': LaunchConfiguration('wander_turn').perform(context),
                'wander_min_time': LaunchConfiguration('wander_min_time').perform(context),
                'wander_max_time': LaunchConfiguration('wander_max_time').perform(context),
            }.items(),
        )
        for k in range(count)
    ]


#launch options and their defaults
def generate_launch_description():
    return LaunchDescription([
        #must match the number of robots the simulation spawned (robot_1 to robot_N)
        DeclareLaunchArgument('num_robots', default_value='3'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        #robot_1 gets this seed, the others count up from it
        DeclareLaunchArgument('seed', default_value='0'),
        DeclareLaunchArgument('deposit_amount', default_value='2.0'),
        DeclareLaunchArgument('scent_gain', default_value='8.0'),
        #wandering: gentler turns kept for 5 to 12 seconds so robots drive further down the long maze corridors before turning, it gave the most coverage in the maze_1 tests
        DeclareLaunchArgument('wander_turn', default_value='0.15'),
        DeclareLaunchArgument('wander_min_time', default_value='5.0'),
        DeclareLaunchArgument('wander_max_time', default_value='12.0'),
        #runs at launch time since it needs the real number of robots
        OpaqueFunction(function=start_ants),
    ])

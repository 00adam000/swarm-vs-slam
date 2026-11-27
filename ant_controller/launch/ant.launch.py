#launch tools: the description, launch options, and starting ROS nodes
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


#starts one ant controller for one robot
def generate_launch_description():
    ant = Node(
        package='ant_controller',
        executable='ant_node',
        #the namespace is the robots name, so the nodes relative topics (cmd_vel, scan, odom_drift) become /robot_1/cmd_vel and so on
        namespace=LaunchConfiguration('robot_name'),
        parameters=[{
            #launch options arrive as text, ParameterValue turns them into a real true/false and a whole number
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
            'seed': ParameterValue(LaunchConfiguration('seed'), value_type=int),
        }],
        output='screen',
    )
    #launch options and their defaults
    return LaunchDescription([
        #which robot this controller drives (robot_1 to robot_5)
        DeclareLaunchArgument('robot_name', default_value='robot_1'),
        #true makes the node use the simulations clock (/clock) and not the computers clock, otherwise the scan looks stale
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        #random seed for the wandering, give each robot a different one so they dont all make the same turns
        DeclareLaunchArgument('seed', default_value='0'),
        ant,
    ])

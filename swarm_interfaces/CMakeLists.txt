#min CMake version and package name
cmake_minimum_required(VERSION 3.8)
project(swarm_interfaces)

#finds the tools: ROS's CMake helpers, message generator, 'std_msgs' (for 'Header')
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

#generates code for every message listed, needed to make from swarm_interfaces.msg import PheromoneDeposit work
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PheromoneDeposit.msg"
  DEPENDENCIES std_msgs
)

#automatically allocates needed runtime parts for messages
ament_export_dependencies(rosidl_default_runtime)
ament_package()

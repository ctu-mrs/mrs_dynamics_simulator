cmake_minimum_required(VERSION 3.5)
project(mrs_dynamics_simulator_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/FixedWingCmd.msg"
  "msg/FixedWingAirData.msg"
  "msg/ThrusterCmd.msg"
  "msg/RocketCmd.msg"
  "msg/RocketStatus.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()

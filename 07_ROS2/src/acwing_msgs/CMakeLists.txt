cmake_minimum_required(VERSION 3.20)
project(acwing_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  msg/Event.msg msg/FlightState.msg msg/Motors.msg
  action/Move.action action/Land.action
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()

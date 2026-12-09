cmake_minimum_required(VERSION 3.20)
project(rover_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ColorDetection.msg"
  "msg/ColorDetectionArray.msg"
  "msg/HitEvent.msg"
  "action/GoToColor.action"
  "action/ExploreRoom.action"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()

cmake_minimum_required(VERSION 3.20)
project(rover_behaviors)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rover_interfaces REQUIRED)

# --- IMU logic (no ROS) -----------------------------------------------------------
add_library(imu_monitor SHARED src/imu_monitor.cpp)
target_include_directories(imu_monitor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

# --- recovery logic (no ROS): TurnBooster + RecoveryManeuver, shared by the behaviours ------
add_library(recovery_maneuver SHARED src/recovery_maneuver.cpp)
target_include_directories(recovery_maneuver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

set(DEPS ${rclcpp_TARGETS} rclcpp_action::rclcpp_action rclcpp_components::component
  ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${std_srvs_TARGETS}
  ${rover_interfaces_TARGETS})

# --- safety layer -----------------------------------------------------------------
add_library(safety_monitor_component SHARED src/safety_monitor_node.cpp)
target_link_libraries(safety_monitor_component imu_monitor ${DEPS})
rclcpp_components_register_node(safety_monitor_component
  PLUGIN "rover_behaviors::SafetyMonitorNode" EXECUTABLE safety_monitor)

# --- action servers ------------------------------------------------------------------
add_library(go_to_color_component SHARED src/go_to_color_server.cpp)
target_link_libraries(go_to_color_component imu_monitor recovery_maneuver ${DEPS})
rclcpp_components_register_node(go_to_color_component
  PLUGIN "rover_behaviors::GoToColorServer" EXECUTABLE go_to_color_server)

add_library(explore_room_component SHARED src/explore_room_server.cpp)
target_link_libraries(explore_room_component imu_monitor recovery_maneuver ${DEPS})
rclcpp_components_register_node(explore_room_component
  PLUGIN "rover_behaviors::ExploreRoomServer" EXECUTABLE explore_room_server)

install(TARGETS imu_monitor recovery_maneuver safety_monitor_component go_to_color_component explore_room_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

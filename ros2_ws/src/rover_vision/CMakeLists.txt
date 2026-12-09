cmake_minimum_required(VERSION 3.20)
project(rover_vision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rover_interfaces REQUIRED)
find_package(std_srvs REQUIRED)
find_package(OpenCV REQUIRED)

# --- core library: colour detection, pure OpenCV (no ROS) ---------------------
add_library(color_detector_core SHARED src/color_detector.cpp)
target_include_directories(color_detector_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(color_detector_core PUBLIC ${OpenCV_LIBS})

# --- colour detection node (component) -> executable `color_detector` ----------
add_library(color_detector_component SHARED src/color_detector_node.cpp)
target_link_libraries(color_detector_component
  color_detector_core ${rclcpp_TARGETS} rclcpp_components::component ${sensor_msgs_TARGETS}
  ${rover_interfaces_TARGETS})
rclcpp_components_register_node(color_detector_component
  PLUGIN "rover_vision::ColorDetectorNode" EXECUTABLE color_detector)

# --- obstacle detection node (component) -> executable `obstacle_detector` -----
add_library(obstacle_detector_component SHARED src/obstacle_detector_node.cpp)
target_include_directories(obstacle_detector_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(obstacle_detector_component
  ${rclcpp_TARGETS} rclcpp_components::component ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${std_srvs_TARGETS}
  ${OpenCV_LIBS})
rclcpp_components_register_node(obstacle_detector_component
  PLUGIN "rover_vision::ObstacleDetectorNode" EXECUTABLE obstacle_detector)

# --- calibration tool -----------------------------------------------------------
add_executable(hsv_tuner src/hsv_tuner.cpp)
target_link_libraries(hsv_tuner ${rclcpp_TARGETS} ${sensor_msgs_TARGETS} ${OpenCV_LIBS})

install(TARGETS color_detector_core color_detector_component obstacle_detector_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS hsv_tuner DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

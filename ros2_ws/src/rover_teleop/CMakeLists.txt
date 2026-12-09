cmake_minimum_required(VERSION 3.20)
project(rover_teleop)

find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)

# keyboard console: drive by hand + start the rover's action behaviours.
# macOS: a `#!/usr/bin/env python3` shebang runs through a system binary, and macOS (SIP) then drops
# DYLD_LIBRARY_PATH -> our message libraries are not found. So install it with the real interpreter path.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS scripts/rover_teleop)  # re-read on every edit
file(READ scripts/rover_teleop _src)
string(REGEX REPLACE "^#![^\n]*" "#!${Python3_EXECUTABLE}" _src "${_src}")
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/rover_teleop "${_src}")
install(PROGRAMS ${CMAKE_CURRENT_BINARY_DIR}/rover_teleop DESTINATION lib/${PROJECT_NAME})

ament_package()

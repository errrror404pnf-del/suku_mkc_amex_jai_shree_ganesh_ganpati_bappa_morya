cmake_minimum_required(VERSION 3.5)
project(uwv_env)

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(gazebo_ros REQUIRED)

# If you have include directories
include_directories(
  include
)

# Export dependencies
ament_export_dependencies(gazebo_ros)

# If you have a plugin or executable to build, you'd add it here.
# For example:
# add_library(my_plugin SHARED src/my_plugin.cpp)
# ament_target_dependencies(my_plugin rclcpp gazebo_ros)

ament_package()


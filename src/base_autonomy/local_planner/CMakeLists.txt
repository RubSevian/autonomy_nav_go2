## @file CMakeLists.txt
# @brief Define build, install and optional regression targets for local_planner.
cmake_minimum_required(VERSION 3.5)
project(local_planner)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(include include/nlohmann)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visibility_graph_msg REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)

add_executable(localPlanner src/localPlanner.cpp)
add_executable(pathFollower src/pathFollower.cpp)

# target_include_directories(pathFollower PUBLIC
#   "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
#   "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")

ament_target_dependencies(localPlanner rclcpp std_msgs sensor_msgs diagnostic_msgs visualization_msgs nav_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs message_filters pcl_ros pcl_conversions visibility_graph_msg)
ament_target_dependencies(pathFollower rclcpp std_msgs sensor_msgs diagnostic_msgs nav_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs message_filters pcl_ros pcl_conversions visibility_graph_msg)

# get_property(dirs DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR} PROPERTY INCLUDE_DIRECTORIES)
# foreach(dir ${dirs})
#   message(WARNING "dir='${dir}'")
# endforeach()

install(TARGETS
  localPlanner
  pathFollower
  DESTINATION lib/${PROJECT_NAME})

install(
  DIRECTORY
  launch
  paths
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_narrow_passage test/test_narrow_passage.cpp)
  ament_add_gtest(test_unicycle_follower test/test_unicycle_follower.cpp)
  ament_add_gtest(test_path_reference test/test_path_reference.cpp)
  ament_add_gtest(test_navigation_input test/test_navigation_input.cpp)
  ament_target_dependencies(test_navigation_input sensor_msgs visibility_graph_msg)
endif()

ament_package()

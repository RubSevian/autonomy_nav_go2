## @file CMakeLists.txt
# @brief Define build, install and optional regression targets for point_lio_unilidar.
cmake_minimum_required(VERSION 3.5)
project(point_lio_unilidar)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -pthread -fexceptions")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fexceptions")

add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")
message("DROOT_DIR = ${DROOT_DIR}")

message("Current CPU archtecture: ${CMAKE_SYSTEM_PROCESSOR}")
if(CMAKE_SYSTEM_PROCESSOR MATCHES "(x86)|(X86)|(amd64)|(AMD64)" )
  include(ProcessorCount)
  ProcessorCount(N)
  message("Processer number:  ${N}")
  if(N GREATER 5)
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM=4)
    message("core for MP:  3")
  elseif(N GREATER 3)
    math(EXPR PROC_NUM "${N} - 2")
    add_definitions(-DMP_EN)
    add_definitions(-DMP_PROC_NUM="${PROC_NUM}")
    message("core for MP:  ${PROC_NUM}")
  else()
    add_definitions(-DMP_PROC_NUM=1)
  endif()
else()
  add_definitions(-DMP_PROC_NUM=1)
endif()

find_package(OpenMP QUIET)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} ${OpenMP_CXX_FLAGS}")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}   ${OpenMP_C_FLAGS}")

find_package(PythonLibs REQUIRED)
find_path(MATPLOTLIB_CPP_INCLUDE_DIRS "matplotlibcpp.h")

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED) 
find_package(PCL REQUIRED COMPONENTS common io)

find_package(Eigen3 REQUIRED)
find_package(PCL 1.8 REQUIRED)

message(Eigen: ${EIGEN3_INCLUDE_DIR})

set(dependencies
  rclcpp
  rclcpp_components
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  visualization_msgs
  pcl_ros
  pcl_conversions
  tf2
  tf2_geometry_msgs
  tf2_sensor_msgs
  tf2_eigen
  tf2_ros
  pcl_ros
)

include_directories(
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${PYTHON_INCLUDE_DIRS}
  include
)

add_executable(pointlio_mapping 
  src/laserMapping.cpp 
  include/ikd-Tree/ikd_Tree.cpp 
  src/parameters.cpp 
  src/preprocess.cpp 
  src/Estimator.cpp
)

ament_export_dependencies(rosidl_default_runtime geometry_msgs nav_msgs rclcpp rclpy std_msgs message_runtime)
ament_target_dependencies(pointlio_mapping ${dependencies})
target_include_directories(pointlio_mapping PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS}
)
target_include_directories(pointlio_mapping PRIVATE ${PYTHON_INCLUDE_DIRS})
target_link_libraries(pointlio_mapping ${PCL_LIBRARIES} ${PYTHON_LIBRARIES})

install(TARGETS
  pointlio_mapping
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch rviz_cfg
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(plane_fit_test tests/plane_fit_test.cpp)
  target_include_directories(plane_fit_test PRIVATE include)
  target_link_libraries(plane_fit_test Eigen3::Eigen)
  target_compile_options(plane_fit_test PRIVATE -UNDEBUG)
  add_test(NAME plane_fit_test COMMAND plane_fit_test)
  add_executable(stage_timing_test tests/stage_timing_test.cpp)
  target_include_directories(stage_timing_test PRIVATE src)
  target_compile_options(stage_timing_test PRIVATE -UNDEBUG)
  add_test(NAME stage_timing_test COMMAND stage_timing_test)
  add_executable(rotation_covariance_test tests/rotation_covariance_test.cpp)
  target_compile_options(rotation_covariance_test PRIVATE -UNDEBUG)
  add_test(NAME rotation_covariance_test COMMAND rotation_covariance_test)
  add_executable(velocity_observation_test tests/velocity_observation_test.cpp)
  target_include_directories(velocity_observation_test PRIVATE src)
  target_compile_options(velocity_observation_test PRIVATE -UNDEBUG)
  add_test(NAME velocity_observation_test COMMAND velocity_observation_test)
  add_executable(odom_publication_gate_test tests/odom_publication_gate_test.cpp)
  target_include_directories(odom_publication_gate_test PRIVATE src)
  target_compile_options(odom_publication_gate_test PRIVATE -UNDEBUG)
  add_test(NAME odom_publication_gate_test COMMAND odom_publication_gate_test)
  add_executable(bounded_sensor_queue_test tests/bounded_sensor_queue_test.cpp)
  target_include_directories(bounded_sensor_queue_test PRIVATE src)
  target_compile_options(bounded_sensor_queue_test PRIVATE -UNDEBUG)
  add_test(NAME bounded_sensor_queue_test COMMAND bounded_sensor_queue_test)
  add_executable(imu_initialization_test tests/imu_initialization_test.cpp)
  target_include_directories(imu_initialization_test PRIVATE src)
  ament_target_dependencies(imu_initialization_test ${dependencies})
  target_link_libraries(imu_initialization_test ${PCL_LIBRARIES})
  target_compile_options(imu_initialization_test PRIVATE -UNDEBUG)
  target_compile_definitions(imu_initialization_test PRIVATE _GLIBCXX_ASSERTIONS)
  add_test(NAME imu_initialization_test COMMAND imu_initialization_test)
endif()

ament_package()

cmake_minimum_required(VERSION 3.28)
project(st180465)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenMP REQUIRED)

# Core library
add_library(lidar_odometry_core
  src/lidar_odometry.cpp
  src/point_cloud_utils.cpp
  src/kdtree.cpp)

target_include_directories(lidar_odometry_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

target_link_libraries(lidar_odometry_core
  Eigen3::Eigen
  ${sensor_msgs_TARGETS}
  OpenMP::OpenMP_CXX)

# ROS2 node
add_executable(odometry_node src/odometry_node.cpp)
target_link_libraries(odometry_node
  lidar_odometry_core
  ${rclcpp_TARGETS}
  ${sensor_msgs_TARGETS})

install(TARGETS odometry_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/rviz2_clean.sh DESTINATION lib/${PROJECT_NAME})

ament_target_dependencies(odometry_node
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  visualization_msgs
  tf2_ros
  tf2_eigen
)

ament_package()
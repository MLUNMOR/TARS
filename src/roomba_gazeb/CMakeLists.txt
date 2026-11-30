cmake_minimum_required(VERSION 3.8)
project(roomba_gazebo)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(kinematics src/kinematics.cpp)

ament_target_dependencies(
  kinematics
  rclcpp
  std_msgs
  geometry_msgs
)

add_executable(odometry src/odometry.cpp)

ament_target_dependencies(
  odometry
  rclcpp
  std_msgs
  sensor_msgs
  nav_msgs
  tf2_ros
)

add_executable(evaluation src/evaluation.cpp)

ament_target_dependencies(
  evaluation
  rclcpp
  nav_msgs
  message_filters
)

install(
  TARGETS kinematics odometry evaluation
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY urdf config launch worlds rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

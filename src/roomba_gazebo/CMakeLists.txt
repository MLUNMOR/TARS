cmake_minimum_required(VERSION 3.8)
project(roomba_gazebo)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)

# Generar mensajes de action
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/MoveToGoal.action"
  DEPENDENCIES action_msgs
)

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

add_executable(action_server src/action_server.cpp)

ament_target_dependencies(
  action_server
  rclcpp
  rclcpp_action
  std_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_ros
)

target_link_libraries(action_server
  ${PROJECT_NAME}__rosidl_generator_cpp
  ${PROJECT_NAME}__rosidl_typesupport_cpp
)

install(
  TARGETS kinematics odometry evaluation action_server
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY urdf config launch worlds rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

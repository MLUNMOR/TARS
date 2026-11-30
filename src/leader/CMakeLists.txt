cmake_minimum_required(VERSION 3.8)
project(leader)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)

# Generate URDF from xacro at build time
find_package(xacro REQUIRED)
xacro_add_files(
  urdf/ugv.urdf.xacro
  INSTALL DESTINATION urdf
)

# Install stripped URDF for robot_state_publisher (under parameter size limit)
install(
  FILES urdf/ugv_stripped.urdf
  DESTINATION share/${PROJECT_NAME}/urdf
)

# Install directories (including worlds)
install(
  DIRECTORY urdf launch config rviz meshes materials worlds
  DESTINATION share/${PROJECT_NAME}
)

# Build hardware plugin library
add_library(ugv_hardware_interface SHARED
  src/ugv_hardware_interface.cpp
)

target_include_directories(ugv_hardware_interface PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(ugv_hardware_interface
  rclcpp
  rclcpp_lifecycle
  geometry_msgs
  nav_msgs
  sensor_msgs
  hardware_interface
  pluginlib
)

# Install hardware plugin library
install(
  TARGETS ugv_hardware_interface
  EXPORT ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

# Install hardware plugin description
install(
  FILES ugv_hardware_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

# Register hardware plugin with pluginlib
include("${pluginlib_DIR}/pluginlib_export_plugin_description_file.cmake")
pluginlib_export_plugin_description_file(
  hardware_interface
  ugv_hardware_plugins.xml
)

# Install Python scripts as executables (without .py extension)
install(
  PROGRAMS leader/teleop_keyboard.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME teleop_keyboard
)
install(
  PROGRAMS leader/publish_urdf.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME publish_urdf
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

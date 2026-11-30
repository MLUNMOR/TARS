cmake_minimum_required(VERSION 3.8)
project(gz_ros2_control_plugin_fix)

find_package(ament_cmake REQUIRED)
find_package(pluginlib REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# Workaround for gz_ros2_control's broken CMake config:
# gz_ros2_control depends on gz-sim8::gz-sim8 and gz-plugin2::gz-plugin2-register
# which don't exist in the vendor packages. Create dummy targets.
add_library(gz-sim8::gz-sim8 INTERFACE IMPORTED)
set_target_properties(gz-sim8::gz-sim8 PROPERTIES
  INTERFACE_INCLUDE_DIRECTORIES "/opt/ros/jazzy/opt/gz_sim_vendor/include/gz/sim8"
  INTERFACE_LINK_LIBRARIES ""
)

add_library(gz-plugin2::gz-plugin2-register INTERFACE IMPORTED)
set_target_properties(gz-plugin2::gz-plugin2-register PROPERTIES
  INTERFACE_INCLUDE_DIRECTORIES "/opt/ros/jazzy/opt/gz_plugin_vendor/include/gz/plugin2"
  INTERFACE_LINK_LIBRARIES ""
)

add_library(gz-plugin2::gz-plugin2 INTERFACE IMPORTED)
set_target_properties(gz-plugin2::gz-plugin2 PROPERTIES
  INTERFACE_INCLUDE_DIRECTORIES "/opt/ros/jazzy/opt/gz_plugin_vendor/include/gz/plugin2"
  INTERFACE_LINK_LIBRARIES ""
)

# Now find gz_ros2_control - it should find the targets
find_package(gz_ros2_control REQUIRED)

# Build the wrapper library
add_library(gz_ros2_control_wrapper SHARED
  src/gz_system_wrapper.cpp
)

# Add all Gazebo vendor include directories
target_include_directories(gz_ros2_control_wrapper PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  /opt/ros/jazzy/opt/gz_sim_vendor/include/gz/sim8
  /opt/ros/jazzy/opt/gz_msgs_vendor/include/gz/msgs10
  /opt/ros/jazzy/opt/gz_transport_vendor/include/gz/transport13
  /opt/ros/jazzy/opt/gz_math_vendor/include/gz/math7
  /opt/ros/jazzy/opt/gz_common_vendor/include/gz/common5
  /opt/ros/jazzy/opt/gz_utils_vendor/include/gz/utils2
  /opt/ros/jazzy/opt/sdformat_vendor/include/gz/sdformat14
  /opt/ros/jazzy/opt/gz_physics_vendor/include/gz/physics7
  /opt/ros/jazzy/opt/gz_sensors_vendor/include/gz/sensors8
  /opt/ros/jazzy/opt/gz_plugin_vendor/include/gz/plugin2
  /opt/ros/jazzy/opt/gz_rendering_vendor/include/gz/rendering8
  /opt/ros/jazzy/opt/gz_fuel_tools_vendor/include/gz/fuel_tools9
  /opt/ros/jazzy/opt/gz_gui_vendor/include/gz/gui8
  /opt/ros/jazzy/opt/gz_cmake_vendor/include/gz/cmake3
)

ament_target_dependencies(gz_ros2_control_wrapper
  gz_ros2_control
  hardware_interface
  rclcpp_lifecycle
  pluginlib
)

# Install the library
install(
  TARGETS gz_ros2_control_wrapper
  EXPORT ${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

# Install the plugin XML
install(
  FILES gz_hardware_plugins_fixed.xml
  DESTINATION share/${PROJECT_NAME}
)

# Register the plugin with pluginlib
include("${pluginlib_DIR}/pluginlib_export_plugin_description_file.cmake")
pluginlib_export_plugin_description_file(
  hardware_interface
  gz_hardware_plugins_fixed.xml
)

ament_package()
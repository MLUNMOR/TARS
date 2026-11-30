#include "leader/ugv_hardware_interface.hpp"

#include <algorithm>
#include <cmath>

namespace leader
{

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using hardware_interface::return_type;

CallbackReturn UGVHardwareInterface::on_init(const hardware_interface::HardwareInfo & hardware_info)
{
  if (hardware_interface::SystemInterface::on_init(hardware_info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  // Resize vectors for 4 joints
  hw_positions_.resize(joint_names_.size(), 0.0);
  hw_velocities_.resize(joint_names_.size(), 0.0);
  hw_commands_.resize(joint_names_.size(), 0.0);

  // Wheel parameters (from URDF)
  wheel_radius_ = 0.0975;  // meters
  wheel_separation_ = 0.51435;  // meters (distance between left and right wheels)

  return CallbackReturn::SUCCESS;
}

CallbackReturn UGVHardwareInterface::on_configure(const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;

  // Create a node for ROS2 communication
  node_ = rclcpp::Node::make_shared("ugv_hardware_interface");

  // Subscribe to diff_drive_controller odometry (bridged from Gazebo)
  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/diff_drive_controller/odom", 10,
    std::bind(&UGVHardwareInterface::odom_callback, this, std::placeholders::_1));

  // Publish cmd_vel to Gazebo (via ros_gz_bridge) - not needed as diff_drive_controller does this
  // But we need to publish wheel commands for the hardware plugin's command interfaces
  // The diff_drive_controller writes to our command interfaces, we don't need to publish cmd_vel

  last_update_time_ = node_->now();

  return CallbackReturn::SUCCESS;
}

CallbackReturn UGVHardwareInterface::on_activate(const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;
  last_update_time_ = node_->now();
  return CallbackReturn::SUCCESS;
}

CallbackReturn UGVHardwareInterface::on_deactivate(const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;
  return CallbackReturn::SUCCESS;
}

CallbackReturn UGVHardwareInterface::on_cleanup(const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;
  odom_sub_.reset();
  node_.reset();
  return CallbackReturn::SUCCESS;
}

CallbackReturn UGVHardwareInterface::on_shutdown(const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;
  return CallbackReturn::SUCCESS;
}

CallbackReturn UGVHardwareInterface::on_error(const rclcpp_lifecycle::State & previous_state)
{
  (void)previous_state;
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> UGVHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    state_interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_POSITION, &hw_positions_[i]);
    state_interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]);
  }
  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> UGVHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    command_interfaces.emplace_back(joint_names_[i], hardware_interface::HW_IF_VELOCITY, &hw_commands_[i]);
  }
  return command_interfaces;
}

return_type UGVHardwareInterface::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  (void)start_interfaces;
  (void)stop_interfaces;
  return return_type::OK;
}

return_type UGVHardwareInterface::read(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  (void)time;
  (void)period;

  // Spin once to process odometry callback
  if (node_) {
    rclcpp::spin_some(node_);
  }

  // Update joint positions from velocities (open-loop integration)
  double dt = period.seconds();
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    hw_positions_[i] += hw_velocities_[i] * dt;
  }

  return return_type::OK;
}

return_type UGVHardwareInterface::write(const rclcpp::Time & time, const rclcpp::Duration & period)
{
  (void)time;
  (void)period;
  // The diff_drive_controller writes wheel velocities to our command interfaces
  // Copy commands to velocities for open-loop simulation
  hw_velocities_ = hw_commands_;
  return return_type::OK;
}

void UGVHardwareInterface::odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  // We could use the odometry to correct joint positions, but for simplicity
  // we use open-loop integration. The odometry from Gazebo is available on
  // /diff_drive_controller/odom for other uses.
  (void)msg;
}

}  // namespace leader

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  leader::UGVHardwareInterface,
  hardware_interface::SystemInterface)
#ifndef LEADER__UGV_HARDWARE_INTERFACE_HPP_
#define LEADER__UGV_HARDWARE_INTERFACE_HPP_

#include <memory>
#include <string>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp/macros.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

namespace leader
{

class UGVHardwareInterface : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  RCLCPP_SMART_PTR_DEFINITIONS(UGVHardwareInterface)

  UGVHardwareInterface() = default;
  ~UGVHardwareInterface() override = default;

  // hardware_interface::SystemInterface overrides
  CallbackReturn on_init(const hardware_interface::HardwareInfo & hardware_info) override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & previous_state) override;
  CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  // Joint names for the 4-wheel UGV
  std::vector<std::string> joint_names_ = {
    "rear_left_wheel_joint",
    "front_left_wheel_joint",
    "rear_right_wheel_joint",
    "front_right_wheel_joint"
  };

  // State storage
  std::vector<double> hw_positions_;
  std::vector<double> hw_velocities_;
  std::vector<double> hw_commands_;

  // Wheel parameters
  double wheel_radius_ = 0.0975;
  double wheel_separation_ = 0.51435;

  // ROS2 interfaces
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Time last_update_time_;

  // Odometry callback
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg);
};

}  // namespace leader

#endif  // LEADER__UGV_HARDWARE_INTERFACE_HPP_
#ifndef GZ_ROS2_CONTROL_PLUGIN_FIX__GZ_SYSTEM_WRAPPER_HPP_
#define GZ_ROS2_CONTROL_PLUGIN_FIX__GZ_SYSTEM_WRAPPER_HPP_

#include <memory>

#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <rclcpp_lifecycle/state.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>

namespace gz_ros2_control_plugin_fix
{

class GazeboSimSystemWrapper : public hardware_interface::SystemInterface
{
public:
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  GazeboSimSystemWrapper();
  ~GazeboSimSystemWrapper() override;

  // Delete copy/move to avoid issues with unique_ptr
  GazeboSimSystemWrapper(const GazeboSimSystemWrapper &) = delete;
  GazeboSimSystemWrapper & operator=(const GazeboSimSystemWrapper &) = delete;
  GazeboSimSystemWrapper(GazeboSimSystemWrapper &&) = default;
  GazeboSimSystemWrapper & operator=(GazeboSimSystemWrapper &&) = default;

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
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace gz_ros2_control_plugin_fix

#endif  // GZ_ROS2_CONTROL_PLUGIN_FIX__GZ_SYSTEM_WRAPPER_HPP_
#include "gz_ros2_control_plugin_fix/gz_system_wrapper.hpp"

// Include Gazebo headers only in the implementation file
#include <gz_ros2_control/gz_system.hpp>

namespace gz_ros2_control_plugin_fix
{

class GazeboSimSystemWrapper::Impl
{
public:
  // Use raw pointer to avoid destructor issues with incomplete GazeboSimSystemPrivate
  gz_ros2_control::GazeboSimSystem* gz_system_ = nullptr;

  Impl() : gz_system_(new gz_ros2_control::GazeboSimSystem()) {}
  ~Impl() = default;  // Don't delete gz_system_ to avoid incomplete type issues
};

GazeboSimSystemWrapper::GazeboSimSystemWrapper()
: impl_(std::make_unique<Impl>())
{
}

GazeboSimSystemWrapper::~GazeboSimSystemWrapper() = default;

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

CallbackReturn GazeboSimSystemWrapper::on_init(const hardware_interface::HardwareInfo & hardware_info)
{
  return impl_->gz_system_->on_init(hardware_info);
}

CallbackReturn GazeboSimSystemWrapper::on_configure(const rclcpp_lifecycle::State & previous_state)
{
  return impl_->gz_system_->on_configure(previous_state);
}

CallbackReturn GazeboSimSystemWrapper::on_activate(const rclcpp_lifecycle::State & previous_state)
{
  return impl_->gz_system_->on_activate(previous_state);
}

CallbackReturn GazeboSimSystemWrapper::on_deactivate(const rclcpp_lifecycle::State & previous_state)
{
  return impl_->gz_system_->on_deactivate(previous_state);
}

CallbackReturn GazeboSimSystemWrapper::on_cleanup(const rclcpp_lifecycle::State & previous_state)
{
  return impl_->gz_system_->on_cleanup(previous_state);
}

CallbackReturn GazeboSimSystemWrapper::on_shutdown(const rclcpp_lifecycle::State & previous_state)
{
  return impl_->gz_system_->on_shutdown(previous_state);
}

CallbackReturn GazeboSimSystemWrapper::on_error(const rclcpp_lifecycle::State & previous_state)
{
  return impl_->gz_system_->on_error(previous_state);
}

std::vector<hardware_interface::StateInterface> GazeboSimSystemWrapper::export_state_interfaces()
{
  return impl_->gz_system_->export_state_interfaces();
}

std::vector<hardware_interface::CommandInterface> GazeboSimSystemWrapper::export_command_interfaces()
{
  return impl_->gz_system_->export_command_interfaces();
}

hardware_interface::return_type GazeboSimSystemWrapper::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  return impl_->gz_system_->perform_command_mode_switch(start_interfaces, stop_interfaces);
}

hardware_interface::return_type GazeboSimSystemWrapper::read(
  const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  return impl_->gz_system_->read(time, period);
}

hardware_interface::return_type GazeboSimSystemWrapper::write(
  const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  return impl_->gz_system_->write(time, period);
}

}  // namespace gz_ros2_control_plugin_fix

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  gz_ros2_control_plugin_fix::GazeboSimSystemWrapper,
  hardware_interface::SystemInterface)
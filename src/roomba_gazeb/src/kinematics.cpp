#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

class KinematicsNode : public rclcpp::Node
{
public:
    KinematicsNode() : Node("kinematics_node")
    {
        wheel_radius_ = this->declare_parameter("wheel_radius", 0.1);
        wheel_separation_ = this->declare_parameter("wheel_separation", 1.0);

        auto kinematics_lambda = [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) -> void
        {
            this->compute_kinematics(*msg);
        };

        velocity_sus_ = this->create_subscription<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10, kinematics_lambda);
        velocity_pb_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("/wheel_controller/commands", 10);
    }

private:
    void compute_kinematics(geometry_msgs::msg::TwistStamped &msg_sus)
    {
        double velocity_right = 0.0;
        double velocity_left = 0.0;

        double v_t = msg_sus.twist.linear.x;
        double w_t = msg_sus.twist.angular.z;   

        const double angular_separation_part = ((wheel_separation_ / 2) * w_t);
        velocity_right = ((v_t + angular_separation_part) / wheel_radius_);
        velocity_left = ((v_t - angular_separation_part) / wheel_radius_);

        std_msgs::msg::Float64MultiArray velocity_msg;
        velocity_msg.data = {velocity_right, velocity_left};
        velocity_pb_->publish(velocity_msg);
    }
    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_sus_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr velocity_pb_;

    double wheel_radius_ = 0.0;
    double wheel_separation_ = 0.0;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<KinematicsNode>());
    rclcpp::shutdown();
    return 0;
}
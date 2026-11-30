#include <iostream>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "nav_msgs/msg/odometry.hpp"

#include "tf2_ros/transform_broadcaster.h"
#include "geometry_msgs/msg/transform_stamped.hpp"

class OdometryNode : public rclcpp::Node
{
public:
    OdometryNode() : Node("odometry_node")
    {
        wheel_radius_ = this->declare_parameter("wheel_radius", 0.1);
        wheel_separation_ = this->declare_parameter("wheel_separation", 1.0);
        odom_frame_ = this->declare_parameter("odom_frame", "/odom");
        base_frame_ = this->declare_parameter("base_frame", "base_footprint");
        integration_ = this->declare_parameter("integration", "exact");

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        auto odometry_lambda = [this](sensor_msgs::msg::JointState::UniquePtr msg) -> void
        {
            this->compute_odometry(*msg);
        };

        joints_sus_ = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 10, odometry_lambda);
        odometry_pb_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    }

private:
    bool get_wheel_position(const sensor_msgs::msg::JointState &msg, const std::string &joint_name, double &position) const
    {
        const auto joint = std::find(msg.name.begin(), msg.name.end(), joint_name);
        if (joint == msg.name.end())
        {
            return false;
        }

        const auto index = std::size_t(std::distance(msg.name.begin(), joint));
        if (index >= msg.position.size())
        {
            return false;
        }

        position = msg.position[index];
        return true;
    }

    void compute_odometry(const sensor_msgs::msg::JointState &msg)
    {
        double right_position = 0.0;
        double left_position = 0.0;
        if (!get_wheel_position(msg, "right_wheel_joint", right_position) ||
            !get_wheel_position(msg, "left_wheel_joint", left_position))
        {
            RCLCPP_WARN(
                this->get_logger(),
                "JointState is missing a wheel joint position");
            return;
        }
        const double current_time = rclcpp::Time(msg.header.stamp).seconds();
        if (is_first_)
        {
            last_time_ = current_time;
            last_right_position_ = right_position;
            last_left_position_ = left_position;
            is_first_ = false;
            return;
        }

        const double dif_time = current_time - last_time_;
        if (dif_time <= 0.0)
        {
            RCLCPP_WARN(get_logger(), "Problemas con la publicacion del tiempo");
            last_time_ = current_time;
            last_right_position_ = right_position;
            last_left_position_ = left_position;
            return;
        }

        const double v_r_t = wheel_radius_ * (right_position - last_right_position_);
        const double v_l_t = wheel_radius_ * (left_position - last_left_position_);
        const double v_t = (v_r_t + v_l_t) / 2.0;
        const double w_t = (v_r_t - v_l_t) / wheel_separation_;
        const double delta_k = theta_;

        if (integration_ == "euler")
        {
            x_ += v_t * std::cos(delta_k);
            y_ += v_t * std::sin(delta_k);
        }
        else if (integration_ == "rk2" || integration_ == "punto_medio" ||
                 (integration_ == "exact" && std::abs(w_t) < 1e-6))
        {
            x_ += v_t * std::cos(delta_k + w_t / 2.0);
            y_ += v_t * std::sin(delta_k + w_t / 2.0);
        }
        else if (integration_ == "exact")
        {
            const double radius = v_t / w_t;
            x_ += radius * (std::sin(delta_k + w_t) - std::sin(delta_k));
            y_ -= radius * (std::cos(delta_k + w_t) - std::cos(delta_k));
        }

        theta_ = std::remainder(delta_k + w_t, 2.0 * M_PI);

        nav_msgs::msg::Odometry odometry_msg;
        odometry_msg.header.stamp = msg.header.stamp;
        odometry_msg.header.frame_id = odom_frame_;
        odometry_msg.child_frame_id = base_frame_;
        odometry_msg.pose.pose.position.x = x_;
        odometry_msg.pose.pose.position.y = y_;
        odometry_msg.pose.pose.orientation.z = std::sin(theta_ / 2.0);
        odometry_msg.pose.pose.orientation.w = std::cos(theta_ / 2.0);
        odometry_msg.twist.twist.linear.x = v_t / dif_time;
        odometry_msg.twist.twist.angular.z = w_t / dif_time;
        odometry_pb_->publish(odometry_msg);

        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = msg.header.stamp;
        tf_msg.header.frame_id = odom_frame_;
        tf_msg.child_frame_id = base_frame_;
        tf_msg.transform.translation.x = x_;
        tf_msg.transform.translation.y = y_;
        tf_msg.transform.translation.z = 0.0;
        tf_msg.transform.rotation = odometry_msg.pose.pose.orientation;
        tf_broadcaster_->sendTransform(tf_msg);

        last_time_ = current_time;
        last_right_position_ = right_position;
        last_left_position_ = left_position;
    }

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sus_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pb_;

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    double wheel_radius_ = 0.0;
    double wheel_separation_ = 0.0;
    std::string odom_frame_ = "";
    std::string base_frame_ = "";
    std::string integration_ = "";

    bool is_first_ = true;
    double last_time_ = 0.0;
    double last_right_position_ = 0.0;
    double last_left_position_ = 0.0;
    double x_ = 0.0;
    double y_ = 0.0;
    double theta_ = 0.0;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdometryNode>());
    rclcpp::shutdown();
    return 0;
}
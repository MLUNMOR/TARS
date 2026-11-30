#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>

#include "message_filters/subscriber.h"
#include "message_filters/synchronizer.h"
#include "message_filters/sync_policies/approximate_time.h"
#include "geometry_msgs/msg/quaternion.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

constexpr double kPi = 3.14159265358979323846;

class EvaluationNode : public rclcpp::Node
{
public:
    using Odometry = nav_msgs::msg::Odometry;
    using SyncPolicy = message_filters::sync_policies::ApproximateTime<Odometry, Odometry>;

    EvaluationNode()
        : Node("evaluation_node"),
          odom_sub_(this, "/odom"),
          ground_truth_sub_(this, "/ground_truth"),
          synchronizer_(SyncPolicy(10), odom_sub_, ground_truth_sub_)
    {
        synchronizer_.setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.05));
        synchronizer_.registerCallback(
            std::bind(&EvaluationNode::evaluate, this, std::placeholders::_1, std::placeholders::_2));
    }

private:
    static double yaw(const geometry_msgs::msg::Quaternion &orientation)
    {
        return std::atan2(
            2.0 * (orientation.w * orientation.z + orientation.x * orientation.y),
            1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z));
    }

    void evaluate(const Odometry::ConstSharedPtr &odom, const Odometry::ConstSharedPtr &ground_truth)
    {
        const auto &estimated_pose = odom->pose.pose;
        const auto &actual_pose = ground_truth->pose.pose;
        const double dx = estimated_pose.position.x - actual_pose.position.x;
        const double dy = estimated_pose.position.y - actual_pose.position.y;
        const double dz = estimated_pose.position.z - actual_pose.position.z;
        const double position_error = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double yaw_error = std::remainder(yaw(estimated_pose.orientation) -
                                                    yaw(actual_pose.orientation),
                                                2.0 * kPi);
        const double linear_x_error =
            odom->twist.twist.linear.x - ground_truth->twist.twist.linear.x;
        const double angular_z_error =
            odom->twist.twist.angular.z - ground_truth->twist.twist.angular.z;

        ++sample_count_;
        squared_position_error_sum_ += position_error * position_error;
        squared_yaw_error_sum_ += yaw_error * yaw_error;

        RCLCPP_INFO_THROTTLE(
            get_logger(), *get_clock(), 1000,
            "Error /odom - /ground_truth: dx=%.4f m, dy=%.4f m, dz=%.4f m, "
            "pos=%.4f m, yaw=%.2f deg, vx=%.4f m/s, wz=%.4f rad/s | "
            "RMSE pos=%.4f m, yaw=%.2f deg (n=%lu)",
            dx, dy, dz, position_error, yaw_error * 180.0 / kPi,
            linear_x_error, angular_z_error,
            std::sqrt(squared_position_error_sum_ / sample_count_),
            std::sqrt(squared_yaw_error_sum_ / sample_count_) * 180.0 / kPi,
            static_cast<unsigned long>(sample_count_));
    }

    message_filters::Subscriber<Odometry> odom_sub_;
    message_filters::Subscriber<Odometry> ground_truth_sub_;
    message_filters::Synchronizer<SyncPolicy> synchronizer_;

    std::uint64_t sample_count_ = 0;
    double squared_position_error_sum_ = 0.0;
    double squared_yaw_error_sum_ = 0.0;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<EvaluationNode>());
    rclcpp::shutdown();
    return 0;
}

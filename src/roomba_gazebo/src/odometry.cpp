#include <cmath>
#include <algorithm>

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
        // Parámetros Ackermann (cargados desde params_file.yaml)
        wheel_radius_ = this->declare_parameter("wheel_radius", 0.05);
        wheelbase_ = this->declare_parameter("wheelbase", 0.4);
        track_width_ = this->declare_parameter("track_width", 0.4);
        odom_frame_ = this->declare_parameter("odom_frame", "odom");
        base_frame_ = this->declare_parameter("base_frame", "base_footprint");
        integration_ = this->declare_parameter("integration", "exact");

        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        auto odometry_lambda = [this](sensor_msgs::msg::JointState::UniquePtr msg) -> void
        {
            this->compute_odometry(*msg);
        };

        joints_sus_ = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 10, odometry_lambda);
        odometry_pb_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);

        RCLCPP_INFO(this->get_logger(), "Ackermann Odometry Node started: wheelbase=%.2f, track_width=%.2f, wheel_radius=%.3f, integration=%s",
                    wheelbase_, track_width_, wheel_radius_, integration_.c_str());
    }

private:
    // Helper para obtener posición de un joint
    bool get_joint_position(const sensor_msgs::msg::JointState &msg, const std::string &joint_name, double &position) const
    {
        const auto joint = std::find(msg.name.begin(), msg.name.end(), joint_name);
        if (joint == msg.name.end()) return false;
        const auto index = std::size_t(std::distance(msg.name.begin(), joint));
        if (index >= msg.position.size()) return false;
        position = msg.position[index];
        return true;
    }

    // Helper para obtener velocidad de un joint
    bool get_joint_velocity(const sensor_msgs::msg::JointState &msg, const std::string &joint_name, double &velocity) const
    {
        const auto joint = std::find(msg.name.begin(), msg.name.end(), joint_name);
        if (joint == msg.name.end()) return false;
        const auto index = std::size_t(std::distance(msg.name.begin(), joint));
        if (index >= msg.velocity.size()) return false;
        velocity = msg.velocity[index];
        return true;
    }

    void compute_odometry(const sensor_msgs::msg::JointState &msg)
    {
        // 1. Leer posiciones ruedas traseras
        double rear_left_pos = 0.0, rear_right_pos = 0.0;
        if (!get_joint_position(msg, "rear_left_wheel_joint", rear_left_pos) ||
            !get_joint_position(msg, "rear_right_wheel_joint", rear_right_pos))
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "JointState missing rear wheel position");
            return;
        }

        // 2. Leer posiciones steering delanteras
        double front_left_steer = 0.0, front_right_steer = 0.0;
        if (!get_joint_position(msg, "front_left_steering_joint", front_left_steer) ||
            !get_joint_position(msg, "front_right_steering_joint", front_right_steer))
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                "JointState missing steering joint position");
            return;
        }

        // 3. Leer velocidades ruedas traseras
        double rear_left_vel = 0.0, rear_right_vel = 0.0;
        get_joint_velocity(msg, "rear_left_wheel_joint", rear_left_vel);
        get_joint_velocity(msg, "rear_right_wheel_joint", rear_right_vel);

        const double current_time = rclcpp::Time(msg.header.stamp).seconds();

        if (is_first_)
        {
            last_time_ = current_time;
            last_rear_left_pos_ = rear_left_pos;
            last_rear_right_pos_ = rear_right_pos;
            is_first_ = false;
            return;
        }

        const double dif_time = current_time - last_time_;
        if (dif_time <= 0.0)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Invalid time step");
            last_time_ = current_time;
            last_rear_left_pos_ = rear_left_pos;
            last_rear_right_pos_ = rear_right_pos;
            return;
        }

        // 4. Modelo bicicleta Ackermann
        // Ángulo de dirección promedio
        const double delta = (front_left_steer + front_right_steer) / 2.0;

        // Velocidad lineal ruedas traseras (m/s)
        const double v_rear_left = wheel_radius_ * rear_left_vel;
        const double v_rear_right = wheel_radius_ * rear_right_vel;
        const double v_rear = (v_rear_left + v_rear_right) / 2.0;

        // Velocidad angular del vehículo (rad/s): ω = v * tan(δ) / L
        const double w_t = (std::fabs(delta) > 1e-6) ? (v_rear * std::tan(delta) / wheelbase_) : 0.0;

        const double delta_k = theta_;  // orientación anterior

        // 5. Integración (3 métodos)
        if (integration_ == "euler")
        {
            x_ += v_rear * std::cos(delta_k) * dif_time;
            y_ += v_rear * std::sin(delta_k) * dif_time;
        }
        else if (integration_ == "rk2" || integration_ == "punto_medio" ||
                 (integration_ == "exact" && std::abs(w_t) < 1e-6))
        {
            // Punto medio (RK2)
            x_ += v_rear * std::cos(delta_k + w_t * dif_time / 2.0) * dif_time;
            y_ += v_rear * std::sin(delta_k + w_t * dif_time / 2.0) * dif_time;
        }
        else if (integration_ == "exact")
        {
            // Integración exacta: arco circular
            if (std::abs(w_t) > 1e-6)
            {
                const double radius = v_rear / w_t;
                x_ += radius * (std::sin(delta_k + w_t * dif_time) - std::sin(delta_k));
                y_ -= radius * (std::cos(delta_k + w_t * dif_time) - std::cos(delta_k));
            }
            else
            {
                // Recta (límite w_t -> 0)
                x_ += v_rear * std::cos(delta_k) * dif_time;
                y_ += v_rear * std::sin(delta_k) * dif_time;
            }
        }

        // Actualizar orientación
        theta_ = std::remainder(delta_k + w_t * dif_time, 2.0 * M_PI);

        // 6. Publicar odometría
        nav_msgs::msg::Odometry odometry_msg;
        odometry_msg.header.stamp = msg.header.stamp;
        odometry_msg.header.frame_id = odom_frame_;
        odometry_msg.child_frame_id = base_frame_;
        odometry_msg.pose.pose.position.x = x_;
        odometry_msg.pose.pose.position.y = y_;
        odometry_msg.pose.pose.orientation.z = std::sin(theta_ / 2.0);
        odometry_msg.pose.pose.orientation.w = std::cos(theta_ / 2.0);
        odometry_msg.twist.twist.linear.x = v_rear;
        odometry_msg.twist.twist.angular.z = w_t;
        odometry_pb_->publish(odometry_msg);

        // 7. Publicar TF odom -> base_footprint
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg.header.stamp = msg.header.stamp;
        tf_msg.header.frame_id = odom_frame_;
        tf_msg.child_frame_id = base_frame_;
        tf_msg.transform.translation.x = x_;
        tf_msg.transform.translation.y = y_;
        tf_msg.transform.translation.z = 0.0;
        tf_msg.transform.rotation = odometry_msg.pose.pose.orientation;
        tf_broadcaster_->sendTransform(tf_msg);

        // 8. Guardar estado para siguiente iteración
        last_time_ = current_time;
        last_rear_left_pos_ = rear_left_pos;
        last_rear_right_pos_ = rear_right_pos;
    }

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sus_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_pb_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    // Parámetros
    double wheel_radius_ = 0.0;
    double wheelbase_ = 0.0;
    double track_width_ = 0.0;
    std::string odom_frame_ = "";
    std::string base_frame_ = "";
    std::string integration_ = "";

    // Estado
    bool is_first_ = true;
    double last_time_ = 0.0;
    double last_rear_left_pos_ = 0.0;
    double last_rear_right_pos_ = 0.0;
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
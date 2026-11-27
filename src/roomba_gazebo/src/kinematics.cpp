#include <algorithm>
#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"

class KinematicsNode : public rclcpp::Node
{
public:
    KinematicsNode() : Node("kinematics_node")
    {
        // Parámetros cargados desde /** en params_file.yaml
        wheel_radius_ = this->declare_parameter("wheel_radius", 0.05);
        wheelbase_ = this->declare_parameter("wheelbase", 0.4);
        track_width_ = this->declare_parameter("track_width", 0.4);
        max_steering_angle_ = this->declare_parameter("max_steering_angle", 0.6108652);
        max_velocity_ = this->declare_parameter("max_velocity", 5.0);

        auto kinematics_lambda = [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) -> void
        {
            this->compute_kinematics(*msg);
        };

        velocity_sus_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
            "/cmd_vel", 10, kinematics_lambda);

        steering_pb_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/front_steering_controller/commands", 10);
        rear_velocity_pb_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
            "/rear_velocity_controller/commands", 10);

        RCLCPP_INFO(this->get_logger(), "Ackermann Kinematics Node started: wheelbase=%.2f, track_width=%.2f, wheel_radius=%.3f", wheelbase_, track_width_, wheel_radius_);
    }

private:
    void compute_kinematics(const geometry_msgs::msg::TwistStamped &msg_sus)
    {
        // Limitar velocidad lineal de entrada
        double v = std::clamp(msg_sus.twist.linear.x, -max_velocity_, max_velocity_);
        double omega = msg_sus.twist.angular.z;

        // 1. Ángulo de dirección (modelo bicicleta)
        // Nota: std::abs(v) evita invertir el ángulo de giro al dar marcha atrás (v < 0)
        double delta = 0.0;
        if (std::abs(v) > 1e-5)
        {
            delta = std::atan2(omega * wheelbase_, std::abs(v));
        }
        delta = std::clamp(delta, -max_steering_angle_, max_steering_angle_);

        // 2. Ángulos ruedas delanteras (Ackermann geometry)
        double delta_left = 0.0;
        double delta_right = 0.0;

        if (std::fabs(delta) > 1e-5)
        {
            double sin_d = std::sin(std::fabs(delta));
            double cos_d = std::cos(std::fabs(delta));
            double denom_left = 2.0 * wheelbase_ * cos_d - track_width_ * sin_d;
            double denom_right = 2.0 * wheelbase_ * cos_d + track_width_ * sin_d;

            if (delta > 0.0)
            {
                delta_left = std::atan2(2.0 * wheelbase_ * sin_d, denom_left);
                delta_right = std::atan2(2.0 * wheelbase_ * sin_d, denom_right);
            }
            else
            {
                delta_left = -std::atan2(2.0 * wheelbase_ * sin_d, denom_right);
                delta_right = -std::atan2(2.0 * wheelbase_ * sin_d, denom_left);
            }
        }

        // 3. Velocidades ruedas traseras (diferencial Ackermann)
        double v_left = 0.0;
        double v_right = 0.0;

        if (std::fabs(delta) > 1e-5)
        {
            double R = wheelbase_ / std::tan(std::fabs(delta)); // radio de giro
            double omega_veh = v / R;                           // yaw rate del vehículo
            double inner = R - track_width_ / 2.0;
            double outer = R + track_width_ / 2.0;

            if (delta > 0.0) // giro izq
            {
                v_left = omega_veh * inner;
                v_right = omega_veh * outer;
            }
            else // giro der
            {
                v_left = omega_veh * outer;
                v_right = omega_veh * inner;
            }

            // Escalar si excede max_velocity
            double max_v = std::max(std::fabs(v_left), std::fabs(v_right));
            if (max_v > max_velocity_)
            {
                double scale = max_velocity_ / max_v;
                v_left *= scale;
                v_right *= scale;
            }
        }
        else
        {
            v_left = v;
            v_right = v;
        }

        // 4. Convertir a rad/s para controlador velocity
        double vel_left_rad = v_left / wheel_radius_;
        double vel_right_rad = v_right / wheel_radius_;

        // Publicar
        std_msgs::msg::Float64MultiArray front_steering_msg;
        front_steering_msg.data = {delta_left, delta_right};
        steering_pb_->publish(front_steering_msg);

        std_msgs::msg::Float64MultiArray rear_velocity_msg;
        rear_velocity_msg.data = {vel_left_rad, vel_right_rad};
        rear_velocity_pb_->publish(rear_velocity_msg);
    }

    rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr velocity_sus_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr steering_pb_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr rear_velocity_pb_;

    double wheel_radius_ = 0.0;
    double wheelbase_ = 0.0;
    double track_width_ = 0.0;
    double max_steering_angle_ = 0.0;
    double max_velocity_ = 0.0;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<KinematicsNode>());
    rclcpp::shutdown();
    return 0;
}
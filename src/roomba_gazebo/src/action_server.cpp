#include <atomic>
#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Matrix3x3.h"

#include "roomba_gazebo/action/move_to_goal.hpp"

using MoveToGoal = roomba_gazebo::action::MoveToGoal;
using GoalHandleMoveToGoal = rclcpp_action::ServerGoalHandle<MoveToGoal>;

class ActionServerNode : public rclcpp::Node
{
public:
    ActionServerNode() : Node("action_server")
    {
        // Parámetros del controlador
        kp_linear_ = this->declare_parameter("kp_linear", 1.0);
        kp_angular_ = this->declare_parameter("kp_angular", 2.0);
        max_linear_vel_ = this->declare_parameter("max_linear_vel", 1.0);
        max_angular_vel_ = this->declare_parameter("max_angular_vel", 1.0);
        goal_tolerance_xy_ = this->declare_parameter("goal_tolerance_xy", 0.05);
        goal_tolerance_theta_ = this->declare_parameter("goal_tolerance_theta", 0.05);
        control_rate_hz_ = this->declare_parameter("control_rate_hz", 50.0);

        // Suscribirse a odometría
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            std::bind(&ActionServerNode::odom_callback, this, std::placeholders::_1));

        // Suscribirse a parada de emergencia (SensorDataQoS para máxima prioridad y mínima latencia)
        emergency_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/emergency_stop", rclcpp::SensorDataQoS(),
            std::bind(&ActionServerNode::emergency_callback, this, std::placeholders::_1));

        // Publicar cmd_vel
        cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);

        // Crear action server
        action_server_ = rclcpp_action::create_server<MoveToGoal>(
            this,
            "move_to_goal",
            std::bind(&ActionServerNode::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            std::bind(&ActionServerNode::handle_cancel, this, std::placeholders::_1),
            std::bind(&ActionServerNode::handle_accepted, this, std::placeholders::_1));

        // Timer para bucle de control
        control_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(static_cast<int>(1000.0 / control_rate_hz_)),
            std::bind(&ActionServerNode::control_loop, this));

        RCLCPP_INFO(this->get_logger(), "Action Server 'move_to_goal' started");
        RCLCPP_INFO(this->get_logger(), "Params: kp_lin=%.2f, kp_ang=%.2f, max_v=%.2f, max_w=%.2f, tol_xy=%.3f, tol_th=%.3f",
                    kp_linear_, kp_angular_, max_linear_vel_, max_angular_vel_, goal_tolerance_xy_, goal_tolerance_theta_);
    }

private:
    // --- Odometría ---
    void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
    {
        current_x_ = msg->pose.pose.position.x;
        current_y_ = msg->pose.pose.position.y;

        tf2::Quaternion q(
            msg->pose.pose.orientation.x,
            msg->pose.pose.orientation.y,
            msg->pose.pose.orientation.z,
            msg->pose.pose.orientation.w);
        tf2::Matrix3x3 m(q);
        double roll, pitch, yaw;
        m.getRPY(roll, pitch, yaw);
        current_theta_ = yaw;

        has_odom_ = true;
    }

    // --- Parada de Emergencia ---
    void emergency_callback(const std_msgs::msg::Bool::SharedPtr msg)
    {
        if (msg->data)
        {
            RCLCPP_ERROR(this->get_logger(), "¡PARADA DE EMERGENCIA ACTIVADA! Deteniendo robot y cancelando metas...");
            emergency_stop_active_ = true;
            goal_active_ = false;
            stop_robot();
        }
        else
        {
            if (emergency_stop_active_)
            {
                RCLCPP_INFO(this->get_logger(), "Parada de emergencia REARMADA / DESACTIVADA. Sistema listo para operar.");
            }
            emergency_stop_active_ = false;
        }
    }

    // --- Action Server Callbacks ---
    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID &uuid,
        std::shared_ptr<const MoveToGoal::Goal> goal)
    {
        if (emergency_stop_active_)
        {
            RCLCPP_ERROR(this->get_logger(),
                         "Rechazando meta (x=%.2f, y=%.2f): ¡El robot está en PARADA DE EMERGENCIA!",
                         goal->x, goal->y);
            return rclcpp_action::GoalResponse::REJECT;
        }

        RCLCPP_INFO(this->get_logger(), "Received goal: x=%.2f, y=%.2f, theta=%.2f",
                    goal->x, goal->y, goal->theta);
        (void)uuid;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandleMoveToGoal> goal_handle)
    {
        RCLCPP_INFO(this->get_logger(), "Cancel requested");
        (void)goal_handle;
        return rclcpp_action::CancelResponse::ACCEPT;
    }

    void handle_accepted(const std::shared_ptr<GoalHandleMoveToGoal> goal_handle)
    {
        std::thread{std::bind(&ActionServerNode::execute, this, std::placeholders::_1), goal_handle}.detach();
    }

    void execute(const std::shared_ptr<GoalHandleMoveToGoal> goal_handle)
    {
        RCLCPP_INFO(this->get_logger(), "Executing goal...");
        const auto goal = goal_handle->get_goal();
        auto feedback = std::make_shared<MoveToGoal::Feedback>();
        auto result = std::make_shared<MoveToGoal::Result>();

        // Esperar a tener odometría
        while (rclcpp::ok() && !has_odom_)
        {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Waiting for odometry...");
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        if (!rclcpp::ok())
        {
            result->success = false;
            result->message = "Node shutdown";
            goal_handle->abort(result);
            return;
        }

        // Verificar si la emergencia se activó mientras esperaba odometría
        if (emergency_stop_active_)
        {
            stop_robot();
            result->success = false;
            result->message = "Goal aborted: Emergency stop is active";
            goal_handle->abort(result);
            return;
        }

        target_x_ = goal->x;
        target_y_ = goal->y;
        target_theta_ = goal->theta;
        goal_active_ = true;

        rclcpp::Rate rate(control_rate_hz_);

        while (rclcpp::ok() && goal_active_)
        {
            // 1. Verificar parada de emergencia (máxima prioridad)
            if (emergency_stop_active_)
            {
                stop_robot();
                result->success = false;
                result->final_x = current_x_;
                result->final_y = current_y_;
                result->final_theta = current_theta_;
                result->message = "Goal aborted: EMERGENCY STOP ACTIVATED";
                goal_handle->abort(result);
                goal_active_ = false;
                break;
            }

            // 2. Verificar cancelación voluntaria por parte del cliente
            if (goal_handle->is_canceling())
            {
                stop_robot();
                result->success = false;
                result->final_x = current_x_;
                result->final_y = current_y_;
                result->final_theta = current_theta_;
                result->message = "Goal canceled";
                goal_handle->canceled(result);
                goal_active_ = false;
                break;
            }

            // Calcular errores
            double dx = target_x_ - current_x_;
            double dy = target_y_ - current_y_;
            double distance = std::hypot(dx, dy);
            double target_angle = std::atan2(dy, dx);
            double angle_error = normalize_angle(target_angle - current_theta_);
            double final_angle_error = normalize_angle(target_theta_ - current_theta_);

            // Publicar feedback
            feedback->current_x = current_x_;
            feedback->current_y = current_y_;
            feedback->current_theta = current_theta_;
            feedback->distance_remaining = distance;
            feedback->angle_remaining = std::abs(final_angle_error);
            goal_handle->publish_feedback(feedback);

            // Verificar si llegamos a la posición
            bool position_reached = distance < goal_tolerance_xy_;
            bool angle_reached = std::abs(final_angle_error) < goal_tolerance_theta_;

            if (position_reached && angle_reached)
            {
                stop_robot();
                result->success = true;
                result->final_x = current_x_;
                result->final_y = current_y_;
                result->final_theta = current_theta_;
                result->message = "Goal reached";
                goal_handle->succeed(result);
                goal_active_ = false;
                break;
            }

            // Control proporcional simple
            double linear_vel = 0.0;
            double angular_vel = 0.0;

            if (!position_reached)
            {
                // Mover hacia la posición objetivo
                linear_vel = kp_linear_ * distance;
                angular_vel = kp_angular_ * angle_error;
            }
            else
            {
                // Solo corregir orientación final
                linear_vel = 0.0;
                angular_vel = kp_angular_ * final_angle_error;
            }

            // Saturar velocidades
            linear_vel = std::clamp(linear_vel, -max_linear_vel_, max_linear_vel_);
            angular_vel = std::clamp(angular_vel, -max_angular_vel_, max_angular_vel_);

            // Publicar cmd_vel
            publish_cmd_vel(linear_vel, angular_vel);

            rate.sleep();
        }

        goal_active_ = false;
    }

    void control_loop()
    {
        if (emergency_stop_active_)
        {
            stop_robot();
            return;
        }

        // El bucle principal está en execute(), este timer es por si acaso
        if (!goal_active_ && has_odom_)
        {
            // Publicar cmd_vel cero si no hay goal activo (seguridad)
            static int zero_count = 0;
            if (zero_count < 2)
            {
                publish_cmd_vel(0.0, 0.0);
                zero_count++;
            }
        }
    }

    void publish_cmd_vel(double linear, double angular)
    {
        geometry_msgs::msg::TwistStamped msg;
        msg.header.stamp = this->now();
        msg.header.frame_id = "base_footprint";
        msg.twist.linear.x = linear;
        msg.twist.angular.z = angular;
        cmd_vel_pub_->publish(msg);
    }

    void stop_robot()
    {
        publish_cmd_vel(0.0, 0.0);
    }

    double normalize_angle(double angle)
    {
        while (angle > M_PI) angle -= 2.0 * M_PI;
        while (angle < -M_PI) angle += 2.0 * M_PI;
        return angle;
    }

    // --- Miembros ---
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_sub_;
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
    rclcpp_action::Server<MoveToGoal>::SharedPtr action_server_;
    rclcpp::TimerBase::SharedPtr control_timer_;

    // Estado de emergencia
    std::atomic<bool> emergency_stop_active_{false};

    // Estado actual
    bool has_odom_ = false;
    double current_x_ = 0.0;
    double current_y_ = 0.0;
    double current_theta_ = 0.0;

    // Objetivo activo
    bool goal_active_ = false;
    double target_x_ = 0.0;
    double target_y_ = 0.0;
    double target_theta_ = 0.0;

    // Parámetros
    double kp_linear_ = 1.0;
    double kp_angular_ = 2.0;
    double max_linear_vel_ = 1.0;
    double max_angular_vel_ = 1.0;
    double goal_tolerance_xy_ = 0.05;
    double goal_tolerance_theta_ = 0.05;
    double control_rate_hz_ = 50.0;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ActionServerNode>());
    rclcpp::shutdown();
    return 0;
}
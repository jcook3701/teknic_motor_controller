// SPDX-License-Identifier: GPL-3.0-or-later
// ROS 2 port of the original command-logging node. No motor actuation.
#include "controller_config.h"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <string>

class ControllerNode : public rclcpp::Node {
public:
    ControllerNode() : Node("trash_bot_motor_controller") {
        ControllerConfig config;
        config.max_velocity = declare_parameter<double>("motor_parameters.max_motor_velocity", 0.0);
        config.max_acceleration = declare_parameter<double>("motor_parameters.max_motor_acceleration", 0.0);
        config.max_torque_percentage = declare_parameter<double>("motor_parameters.max_motor_torque_percentage", 0.0);
        config.motor_count = declare_parameter<std::int64_t>("vehicle_parameters.number_of_motors", 2);
        config.gear_ratio = declare_parameter<std::vector<std::int64_t>>(
            "vehicle_parameters.gear_ratio", {1, 1});
        config.wheel_base = declare_parameter<double>("vehicle_parameters.wheel_base", 0.0);
        config.wheel_radius = declare_parameter<double>("vehicle_parameters.wheel_radius", 0.0);
        declare_parameter<std::int64_t>("motor_parameters.encoder_resolution", 2844);
        declare_parameter<double>("vehicle_parameters.tire_deflection", 1.042);
        declare_parameter<double>("vehicle_parameters.diameter_mod", 1.0);
        const auto topic = declare_parameter<std::string>("cmd_vel", "~/cmd_vel");
        config.validate();
        RCLCPP_INFO_STREAM(get_logger(), "max_motor_velocity: " << config.max_velocity);
        RCLCPP_INFO_STREAM(get_logger(), "max_motor_acceleration: " << config.max_acceleration);
        RCLCPP_INFO_STREAM(get_logger(), "max_motor_torque: " << config.max_torque_percentage);
        RCLCPP_INFO_STREAM(get_logger(), "number_of_motors: " << config.motor_count);
        RCLCPP_INFO_STREAM(get_logger(), "gear_ratio: " << config.gear_ratio[0] << ":" << config.gear_ratio[1]);
        RCLCPP_INFO_STREAM(get_logger(), "wheel_base: " << config.wheel_base);
        RCLCPP_INFO_STREAM(get_logger(), "wheel_radius: " << config.wheel_radius);
        RCLCPP_INFO(get_logger(), "Command logging only; no hardware access.");
        subscription_ = create_subscription<geometry_msgs::msg::Twist>(
            topic, 1000, [this](const geometry_msgs::msg::Twist::SharedPtr message) {
                RCLCPP_INFO_STREAM(get_logger(), "Subscriber velocities: linear=("
                    << message->linear.x << ", " << message->linear.y << ", "
                    << message->linear.z << ") angular=(" << message->angular.x
                    << ", " << message->angular.y << ", " << message->angular.z << ")");
            });
    }

private:
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    try {
        rclcpp::spin(std::make_shared<ControllerNode>());
    } catch (const std::exception &error) {
        RCLCPP_ERROR(rclcpp::get_logger("trash_bot_motor_controller"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}

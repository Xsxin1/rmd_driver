#pragma once

#include <chrono>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <thread>

#include "usb_can/can_bus.h"
#include "usb_can/motor.h"

namespace usb_can {

using namespace motor;

class ControlNode : public rclcpp::Node {
   public:
    ControlNode(const rclcpp::NodeOptions& options);
    ~ControlNode();

   private:
    void controlCallback(const std_msgs::msg::Float32::SharedPtr msg);

    std::shared_ptr<Motor> motor_yaw_;
    MotorStatus status_yaw_;

    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr target_sub_;
};

}  // namespace usb_can
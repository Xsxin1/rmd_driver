#pragma once

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/transform_broadcaster.h>

#include <chrono>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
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
    void anglePoolingCallback();

    std::shared_ptr<Motor> motor_yaw_;
    MotorStatus status_yaw_;

    bool enable_;
    int max_speed_;

    rclcpp::TimerBase::SharedPtr angle_pooling_timer_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr target_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;

    std::shared_ptr<rclcpp::ParameterEventHandler> param_sub_;
    rclcpp::ParameterEventCallbackHandle::SharedPtr event_callback_handle_;
    void declareParam();
    void paramCallback(const rcl_interfaces::msg::ParameterEvent& event);
};

}  // namespace usb_can
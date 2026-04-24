#pragma once

#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <chrono>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <thread>

#include "auto_aim_interfaces/msg/control.hpp"
#include "auto_aim_interfaces/msg/motor_info.hpp"
#include "auto_aim_interfaces/msg/motor_infos.hpp"
#include "rmd_driver/can_bus.h"
#include "rmd_driver/motor.h"

namespace rmd_driver
{

using namespace motor;

class ControlNode : public rclcpp::Node
{
  public:
  ControlNode(const rclcpp::NodeOptions &options);
  ~ControlNode();

  private:
  void controlCallback(const auto_aim_interfaces::msg::Control::SharedPtr msg);
  void anglePoolingCallback();

  std::shared_ptr<Motor> motor_yaw_;
  MotorStatus status_yaw_;

  std::shared_ptr<Motor> motor_pitch_;
  MotorStatus status_pitch_;

  bool enable_;
  double lidar_pitch_angle;
  double lidar_yaw_angle;

  rclcpp::TimerBase::SharedPtr angle_pooling_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  rclcpp::Subscription<auto_aim_interfaces::msg::Control>::SharedPtr
      target_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr
      lidar_pose_sub_;
  void lidarCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr set_zero_point_srv_;
  void setZeroPointServiceCallback(
      const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  rclcpp::Publisher<auto_aim_interfaces::msg::MotorInfos>::SharedPtr
      motor_infos_pub_;

  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;

  // 参数
  std::shared_ptr<rclcpp::ParameterEventHandler> param_sub_;
  rclcpp::ParameterEventCallbackHandle::SharedPtr event_callback_handle_;
  void declareParams();
  void paramsEventCB(const rcl_interfaces::msg::ParameterEvent &event);
  void initPIDs();
};

} // namespace rmd_driver

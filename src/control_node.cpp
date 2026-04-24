#include "rmd_driver/control_node.h"

#include "rmd_driver/params.h"

#include <sstream>

namespace rmd_driver
{

ControlNode::ControlNode(const rclcpp::NodeOptions &options) :
    Node("control_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Start ControlNode!");

  // 初始化CAN总线
  auto &can_bus = can::CanBus::getInstance();
  while (!can_bus.open(VCI_USBCAN1, 0, 0))
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to open CAN bus");
    rclcpp::sleep_for(std::chrono::seconds(1));
  }

  // 配置CAN参数 (1Mbps)
  InitConfig config;
  config.acceptanceCode = 0;
  config.acceptanceMask = 0xFFFFFFFF;
  config.filter = 1;
  config.timing0 = 0x1400 & 0xFF;
  config.timing1 = 0x1400 >> 8;
  config.mode = 0;

  if (!can_bus.init(config) || !can_bus.start())
  {
    RCLCPP_ERROR(this->get_logger(), "Failed to init CAN bus");
  }

  motor_yaw_ = std::make_shared<Motor>(5);
  motor_yaw_->readStatus(status_yaw_);

  motor_pitch_ = std::make_shared<Motor>(3);
  motor_pitch_->readStatus(status_pitch_);

  std::cout << "MotorYaw - Temp: " << (int)status_yaw_.temperature
            << "°C, Speed: " << status_yaw_.speed << "dps"
            << " torque_current: " << status_yaw_.torque_current
            << " voltage: " << status_yaw_.voltage
            << " angle: " << status_yaw_.angle << std::endl;

  std::cout << "MotorPitch - Temp: " << (int)status_pitch_.temperature
            << "°C, Speed: " << status_pitch_.speed << "dps"
            << " torque_current: " << status_pitch_.torque_current
            << " voltage: " << status_pitch_.voltage
            << " angle: " << status_pitch_.angle << std::endl;

  declareParams();

  initPIDs();

  motor_yaw_->readPIDs();
  motor_pitch_->readPIDs();
  for (int i = 0; i < 10; i++)
  {
    std::string pid_name;
    switch (i)
    {
    case 1:
      pid_name = "Current P";
      break;
    case 2:
      pid_name = "Current I";
      break;
    case 4:
      pid_name = "Speed P";
      break;
    case 5:
      pid_name = "Speed I";
      break;
    case 7:
      pid_name = "Position P";
      break;
    case 8:
      pid_name = "Position I";
      break;
    case 9:
      pid_name = "Position D";
      break;

    default:
      break;
    }
    if (pid_name.empty())
    {
      continue;
    }
    std::cout << "MotorYaw " << pid_name << ": \t" << motor_yaw_->getPID(i)
              << " \t";
    std::cout << "MotorPitch " << pid_name << ": \t" << motor_pitch_->getPID(i)
              << std::endl;
  }

  param_sub_ = std::make_shared<rclcpp::ParameterEventHandler>(this);

  event_callback_handle_ = param_sub_->add_parameter_event_callback(
      std::bind(&ControlNode::paramsEventCB, this, std::placeholders::_1));

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  target_sub_ = this->create_subscription<auto_aim_interfaces::msg::Control>(
      "tracker/control", 10,
      std::bind(&ControlNode::controlCallback, this, std::placeholders::_1));

  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);

  enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "controller/enable_motor", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg)
      {
        enable_ = msg->data;
        if (enable_)
        {
          RCLCPP_INFO(this->get_logger(), "Motor enabled");
        }
        else
        {
          motor_yaw_->motorOff();
          motor_pitch_->motorOff();
          RCLCPP_INFO(this->get_logger(), "Motor disabled");
        }
      });

  lidar_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/lidar/tracker/target", 10,
      std::bind(&ControlNode::lidarCallback, this, std::placeholders::_1));

  angle_pooling_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(3),
      std::bind(&ControlNode::anglePoolingCallback, this));

  motor_infos_pub_ =
      this->create_publisher<auto_aim_interfaces::msg::MotorInfos>(
          "tracker/motor_info", 10);

  set_zero_point_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "controller/set_zero_point",
      std::bind(&ControlNode::setZeroPointServiceCallback, this,
                std::placeholders::_1, std::placeholders::_2));

  enable_ = true;
}

ControlNode::~ControlNode()
{
  auto &can_bus = can::CanBus::getInstance();
  // motor_yaw_->setActiveReplyState(false, 1);
  // motor_pitch_->setActiveReplyState(false, 1);
  motor_yaw_->motorOff();
  motor_pitch_->motorOff();
  can_bus.close();
  RCLCPP_INFO(this->get_logger(), "Shut down ControlNode!");
}

void ControlNode::controlCallback(
    const auto_aim_interfaces::msg::Control::SharedPtr msg)
{
  // RCLCPP_INFO(this->get_logger(), "Received Pitch: %.2f ,Yaw: %.2f",
  // msg->pitch,
  //             msg->yaw);

  if (msg->has_target)
  {
    lidar_pitch_angle = msg->pitch;
    lidar_yaw_angle = msg->yaw;
  }
  else if (!Params::use_lidar)
  {
    return;
  }

  int32_t yaw_i32 =
      static_cast<int32_t>(lidar_yaw_angle * 100); // 转换为0.01度单位
  int32_t pitch_i32 =
      static_cast<int32_t>(lidar_pitch_angle * 100); // 转换为0.01度单位
  if (enable_)
  {
    if (yaw_i32 > 100 * Params::max_angle || yaw_i32 < -100 * Params::max_angle)
    {
      RCLCPP_ERROR(this->get_logger(), "Target yaw angle out of range");
      return;
    }
    if (pitch_i32 > 100 * Params::max_angle ||
        pitch_i32 < -100 * Params::max_angle)
    {
      RCLCPP_ERROR(this->get_logger(), "Target pitch angle out of range");
      return;
    }
    motor_yaw_->positionControlAsync(yaw_i32, Params::max_speed);
    motor_pitch_->positionControlAsync(pitch_i32, Params::max_speed);
    // motor_pitch_->motorOff();
    // motor_yaw_->motorOff();
  }
  else
  {
    RCLCPP_INFO(this->get_logger(), "Motor is disabled");
  }
}

void ControlNode::lidarCallback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  std::string fixed_frame_ = "lidar_link";
  std::string target_frame_ = "gimbal_link";

  geometry_msgs::msg::PoseStamped gimbal_ps;
  gimbal_ps.header.stamp = msg->header.stamp;
  gimbal_ps.header.frame_id = fixed_frame_;
  gimbal_ps.pose.position.x = msg->pose.position.x;
  gimbal_ps.pose.position.y = msg->pose.position.y;
  gimbal_ps.pose.position.z = msg->pose.position.z;
  gimbal_ps.pose.orientation = tf2::toMsg(tf2::Quaternion(0, 0, 0, 1));

  try
  {
    gimbal_ps.pose = tf2_buffer_->transform(gimbal_ps, target_frame_).pose;
    gimbal_ps.header.frame_id = target_frame_;
  }
  catch (const tf2::ExtrapolationException &ex)
  {
    RCLCPP_ERROR(get_logger(), "Error while transforming %s", ex.what());
  }

  lidar_yaw_angle =
      atan2(gimbal_ps.pose.position.y, gimbal_ps.pose.position.x) * 180.0 /
      M_PI;
  lidar_pitch_angle =
      atan2(gimbal_ps.pose.position.z, gimbal_ps.pose.position.x) * 180.0 /
      M_PI;

  RCLCPP_DEBUG(this->get_logger(), "Received lidar target: ,p:%.2f ,y:%.2f",
               lidar_pitch_angle, lidar_yaw_angle);
}

void ControlNode::anglePoolingCallback()
{
  std::chrono::steady_clock::time_point start_time =
      std::chrono::steady_clock::now();

  double yaw_angle, pitch_angle;
  // motor_yaw_->requestMultiTurnAngle();
  // motor_pitch_->requestMultiTurnAngle();
  uint8_t data[8] = {0};
  data[0] = static_cast<uint8_t>(Command::READ_MULTI_ANGLE); // 0x93
  motor_yaw_->sendCommandToAll(Command::READ_MULTI_ANGLE, data, 8);
  motor_yaw_->sendCommandToAll(Command::READ_STATUS_2, data, 8);

  yaw_angle = motor_yaw_->readMultiAngle();
  pitch_angle = motor_pitch_->readMultiAngle();

  geometry_msgs::msg::TransformStamped t;
  // timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
  // t.header.stamp =
  //     this->now() - rclcpp::Duration::from_seconds(timestamp_offset_);
  t.header.stamp = this->now();
  t.header.frame_id = "tripod_link";
  t.child_frame_id = "gimbal_link";
  tf2::Quaternion q;
  q.setRPY(0, pitch_angle * M_PI / 180.0, yaw_angle * M_PI / 180.0);
  t.transform.rotation = tf2::toMsg(q);
  tf_broadcaster_->sendTransform(t);

  auto yaw_status = motor_yaw_->getStatus();
  auto pitch_status = motor_pitch_->getStatus();

  auto motor_infos_msg = auto_aim_interfaces::msg::MotorInfos();
  auto motor_info_msg = auto_aim_interfaces::msg::MotorInfo();
  motor_info_msg.name = "yaw";
  motor_info_msg.current = yaw_status.torque_current * 0.01;
  motor_info_msg.angle = yaw_angle;
  motor_info_msg.speed = yaw_status.speed;
  motor_infos_msg.motors.push_back(motor_info_msg);

  motor_info_msg.name = "pitch";
  motor_info_msg.current = pitch_status.torque_current * 0.01;
  motor_info_msg.angle = pitch_angle;
  motor_info_msg.speed = pitch_status.speed;
  motor_infos_msg.motors.push_back(motor_info_msg);

  motor_infos_pub_->publish(motor_infos_msg);

  std::chrono::steady_clock::time_point end_time =
      std::chrono::steady_clock::now();
  std::chrono::duration<double, std::milli> elapsed = end_time - start_time;
  // RCLCPP_INFO_THROTTLE(
  //     this->get_logger(), *this->get_clock(), 1000,
  //     "Yaw Angle: %.2f, Pitch Angle: %.2f, Callback Time: %.3f ms",
  //     yaw_angle, pitch_angle, elapsed.count());
}

void ControlNode::setZeroPointServiceCallback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;

  const bool yaw_ok = motor_yaw_->setCurrentAsEncoderZero();
  const bool pitch_ok = motor_pitch_->setCurrentAsEncoderZero();
  response->success = yaw_ok && pitch_ok;

  std::ostringstream oss;
  if (response->success)
  {
    oss << "Set current position as zero point for yaw and pitch succeeded";
    RCLCPP_INFO(this->get_logger(), "%s", oss.str().c_str());
    motor_yaw_->resetSystem();
    motor_pitch_->resetSystem();
  }
  else
  {
    oss << "Set zero point failed:";
    if (!yaw_ok)
    {
      oss << " yaw";
    }
    if (!pitch_ok)
    {
      oss << " pitch";
    }
    RCLCPP_ERROR(this->get_logger(), "%s", oss.str().c_str());
  }

  response->message = oss.str();
}

void ControlNode::paramsEventCB(
    const rcl_interfaces::msg::ParameterEvent &event)
{
  for (const auto &changed_param : event.changed_parameters)
  {
    if (changed_param.name == "controller.yaw_position_p")
      motor_yaw_->writePIDToRAM(PIDIndex::POSITION_KP,
                                changed_param.value.double_value);
    if (changed_param.name == "controller.yaw_position_i")
      motor_yaw_->writePIDToRAM(PIDIndex::POSITION_KI,
                                changed_param.value.double_value);
    if (changed_param.name == "controller.yaw_position_d")
      motor_yaw_->writePIDToRAM(PIDIndex::POSITION_KD,
                                changed_param.value.double_value);
    if (changed_param.name == "controller.pitch_position_p")
      motor_pitch_->writePIDToRAM(PIDIndex::POSITION_KP,
                                  changed_param.value.double_value);
    if (changed_param.name == "controller.pitch_position_i")
      motor_pitch_->writePIDToRAM(PIDIndex::POSITION_KI,
                                  changed_param.value.double_value);
    if (changed_param.name == "controller.pitch_position_d")
      motor_pitch_->writePIDToRAM(PIDIndex::POSITION_KD,
                                  changed_param.value.double_value);
    if (changed_param.name == "controller.yaw_current_p")
      motor_yaw_->writePIDToRAM(PIDIndex::CURRENT_KP,
                                changed_param.value.double_value);
    if (changed_param.name == "controller.yaw_current_i")
      motor_yaw_->writePIDToRAM(PIDIndex::CURRENT_KI,
                                changed_param.value.double_value);
    if (changed_param.name == "controller.pitch_current_p")
      motor_pitch_->writePIDToRAM(PIDIndex::CURRENT_KP,
                                  changed_param.value.double_value);
    if (changed_param.name == "controller.pitch_current_i")
      motor_pitch_->writePIDToRAM(PIDIndex::CURRENT_KI,
                                  changed_param.value.double_value);
    if (changed_param.name == "controller.yaw_speed_p")
      motor_yaw_->writePIDToRAM(PIDIndex::SPEED_KP,
                                changed_param.value.double_value);
    if (changed_param.name == "controller.yaw_speed_i")
      motor_yaw_->writePIDToRAM(PIDIndex::SPEED_KI,
                                changed_param.value.double_value);
    if (changed_param.name == "controller.pitch_speed_p")
      motor_pitch_->writePIDToRAM(PIDIndex::SPEED_KP,
                                  changed_param.value.double_value);
    if (changed_param.name == "controller.pitch_speed_i")
      motor_pitch_->writePIDToRAM(PIDIndex::SPEED_KI,
                                  changed_param.value.double_value);

    auto int_it =
        std::find_if(Params::int_params.begin(), Params::int_params.end(),
                     [&changed_param](const auto &param)
                     { return param.name == changed_param.name; });
    if (int_it != Params::int_params.end())
    {
      int_it->storage_ref = changed_param.value.integer_value;
    }
    auto double_it =
        std::find_if(Params::double_params.begin(), Params::double_params.end(),
                     [&changed_param](const auto &param)
                     { return param.name == changed_param.name; });
    if (double_it != Params::double_params.end())
    {
      double_it->storage_ref = changed_param.value.double_value;
      RCLCPP_INFO(this->get_logger(), "Parameter %s changed to %f",
                  changed_param.name.c_str(), changed_param.value.double_value);
    }
    auto bool_it =
        std::find_if(Params::bool_params.begin(), Params::bool_params.end(),
                     [&changed_param](const auto &param)
                     { return param.name == changed_param.name; });
    if (bool_it != Params::bool_params.end())
    {
      bool_it->storage_ref = changed_param.value.bool_value;
    }
    auto string_it =
        std::find_if(Params::string_params.begin(), Params::string_params.end(),
                     [&changed_param](const auto &param)
                     { return param.name == changed_param.name; });
    if (string_it != Params::string_params.end())
    {
      string_it->storage_ref = changed_param.value.string_value;
    }
  }
}

void ControlNode::declareParams()
{
  for (auto &param : Params::int_params)
  {
    this->declare_parameter(param.name, param.default_value);
    param.storage_ref = this->get_parameter(param.name).get_value<int>();
  }
  for (auto &param : Params::double_params)
  {
    this->declare_parameter(param.name, param.default_value);
    param.storage_ref = this->get_parameter(param.name).get_value<double>();
    if (param.name == "yaw_position_p")
      motor_yaw_->writePIDToRAM(PIDIndex::POSITION_KP, param.storage_ref);
    if (param.name == "yaw_position_i")
      motor_yaw_->writePIDToRAM(PIDIndex::POSITION_KI, param.storage_ref);
    if (param.name == "yaw_position_d")
      motor_yaw_->writePIDToRAM(PIDIndex::POSITION_KD, param.storage_ref);
    if (param.name == "pitch_position_p")
      motor_pitch_->writePIDToRAM(PIDIndex::POSITION_KP, param.storage_ref);
    if (param.name == "pitch_position_i")
      motor_pitch_->writePIDToRAM(PIDIndex::POSITION_KI, param.storage_ref);
    if (param.name == "pitch_position_d")
      motor_pitch_->writePIDToRAM(PIDIndex::POSITION_KD, param.storage_ref);
    if (param.name == "yaw_current_p")
      motor_yaw_->writePIDToRAM(PIDIndex::CURRENT_KP, param.storage_ref);
    if (param.name == "yaw_current_i")
      motor_yaw_->writePIDToRAM(PIDIndex::CURRENT_KI, param.storage_ref);
    if (param.name == "pitch_current_p")
      motor_pitch_->writePIDToRAM(PIDIndex::CURRENT_KP, param.storage_ref);
    if (param.name == "pitch_current_i")
      motor_pitch_->writePIDToRAM(PIDIndex::CURRENT_KI, param.storage_ref);
    if (param.name == "yaw_speed_p")
      motor_yaw_->writePIDToRAM(PIDIndex::SPEED_KP, param.storage_ref);
    if (param.name == "yaw_speed_i")
      motor_yaw_->writePIDToRAM(PIDIndex::SPEED_KI, param.storage_ref);
    if (param.name == "pitch_speed_p")
      motor_pitch_->writePIDToRAM(PIDIndex::SPEED_KP, param.storage_ref);
    if (param.name == "pitch_speed_i")
      motor_pitch_->writePIDToRAM(PIDIndex::SPEED_KI, param.storage_ref);
  }
  for (auto &param : Params::bool_params)
  {
    this->declare_parameter(param.name, param.default_value);
    param.storage_ref = this->get_parameter(param.name).get_value<bool>();
  }
  for (auto &param : Params::string_params)
  {
    this->declare_parameter(param.name, param.default_value);
    param.storage_ref =
        this->get_parameter(param.name).get_value<std::string>();
  }
  for (auto &param : Params::int_vec_params)
  {
    this->declare_parameter(param.name, param.default_value);
  }
  for (auto &param : Params::double_vec_params)
  {
    this->declare_parameter(param.name, param.default_value);
  }
  for (auto &param : Params::string_vec_params)
  {
    this->declare_parameter(param.name, param.default_value);
  }
  for (auto &param : Params::bool_vec_params)
  {
    this->declare_parameter(param.name, param.default_value);
  }
}

void ControlNode::initPIDs()
{
  using namespace motor;

  motor_yaw_->writePIDToRAM(PIDIndex::CURRENT_KP, Params::yaw_current_p);
  motor_yaw_->writePIDToRAM(PIDIndex::CURRENT_KI, Params::yaw_current_i);
  motor_yaw_->writePIDToRAM(PIDIndex::SPEED_KP, Params::yaw_speed_p);
  motor_yaw_->writePIDToRAM(PIDIndex::SPEED_KI, Params::yaw_speed_i);
  motor_yaw_->writePIDToRAM(PIDIndex::POSITION_KP, Params::yaw_position_p);
  motor_yaw_->writePIDToRAM(PIDIndex::POSITION_KI, Params::yaw_position_i);
  motor_yaw_->writePIDToRAM(PIDIndex::POSITION_KD, Params::yaw_position_d);

  motor_pitch_->writePIDToRAM(PIDIndex::CURRENT_KP, Params::pitch_current_p);
  motor_pitch_->writePIDToRAM(PIDIndex::CURRENT_KI, Params::pitch_current_i);
  motor_pitch_->writePIDToRAM(PIDIndex::SPEED_KP, Params::pitch_speed_p);
  motor_pitch_->writePIDToRAM(PIDIndex::SPEED_KI, Params::pitch_speed_i);
  motor_pitch_->writePIDToRAM(PIDIndex::POSITION_KP, Params::pitch_position_p);
  motor_pitch_->writePIDToRAM(PIDIndex::POSITION_KI, Params::pitch_position_i);
  motor_pitch_->writePIDToRAM(PIDIndex::POSITION_KD, Params::pitch_position_d);
}
} // namespace rmd_driver

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(rmd_driver::ControlNode)

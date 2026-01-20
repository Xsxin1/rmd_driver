#include "usb_can/control_node.h"

namespace usb_can {

ControlNode::ControlNode(const rclcpp::NodeOptions& options)
    : Node("control_node", options) {
    RCLCPP_INFO(this->get_logger(), "Start ControlNode!");

    // 初始化CAN总线
    auto& can_bus = can::CanBus::getInstance();
    if (!can_bus.open(VCI_USBCAN1, 0, 0)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open CAN bus");
    }

    // 配置CAN参数 (1Mbps)
    InitConfig config;
    config.acceptanceCode = 0;
    config.acceptanceMask = 0xFFFFFFFF;
    config.filter = 1;
    config.timing0 = 0x1400 & 0xFF;
    config.timing1 = 0x1400 >> 8;
    config.mode = 0;

    if (!can_bus.init(config) || !can_bus.start()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to init CAN bus");
    }

    motor_yaw_ = std::make_shared<Motor>(5);
    motor_yaw_->readStatus(status_yaw_);

    std::cout << "Motor1 - Temp: " << (int)status_yaw_.temperature
              << "°C, Speed: " << status_yaw_.speed << "dps"
              << " torque_current: " << status_yaw_.torque_current
              << " voltage: " << status_yaw_.voltage
              << " angle: " << status_yaw_.angle << std::endl;

    motor_yaw_->readPIDs();
    for (int i = 0; i < 10; i++) {
        std::cout << "PID " << i << ": " << motor_yaw_->getPID(i) << std::endl;
    }

    declareParam();

    param_sub_ = std::make_shared<rclcpp::ParameterEventHandler>(this);

    event_callback_handle_ = param_sub_->add_parameter_event_callback(
        std::bind(&ControlNode::paramCallback, this, std::placeholders::_1));

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    motor_yaw_->positionControlSync(0, 500);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    target_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "/target_angle", 10,
        std::bind(&ControlNode::controlCallback, this, std::placeholders::_1));

    enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/enable_motor", 10, [this](const std_msgs::msg::Bool::SharedPtr msg) {
            enable_ = msg->data;
            if (enable_) {
                RCLCPP_INFO(this->get_logger(), "Motor enabled");
            } else {
                motor_yaw_->motorOff();
                RCLCPP_INFO(this->get_logger(), "Motor disabled");
            }
        });

    angle_pooling_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(1),
        std::bind(&ControlNode::anglePoolingCallback, this));

    enable_ = true;
}

ControlNode::~ControlNode() {
    auto& can_bus = can::CanBus::getInstance();
    motor_yaw_->motorOff();
    can_bus.close();
    RCLCPP_INFO(this->get_logger(), "Shut down ControlNode!");
}

void ControlNode::controlCallback(const std_msgs::msg::Float32::SharedPtr msg) {
    RCLCPP_INFO(this->get_logger(), "Received target angle: %.2f", msg->data);
    int32_t position =
        static_cast<int32_t>(msg->data * 100);  // 转换为0.01度单位
    if (enable_) {
        if (position > 18000 || position < -18000) {
            RCLCPP_ERROR(this->get_logger(), "Target angle out of range");
            return;
        } else {
            // motor_yaw_->positionControlSync(position, max_speed_);
            motor_yaw_->positionControlAsync(position, max_speed_);
            // std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    } else {
        RCLCPP_INFO(this->get_logger(), "Motor is disabled");
    }
}

void ControlNode::anglePoolingCallback() {
    std::chrono::steady_clock::time_point start_time =
        std::chrono::steady_clock::now();

    double multi_angle;
    motor_yaw_->requestMultiTurnAngle();

    multi_angle = motor_yaw_->readMultiAngle();
    geometry_msgs::msg::TransformStamped t;
    // timestamp_offset_ = this->get_parameter("timestamp_offset").as_double();
    // t.header.stamp =
    //     this->now() - rclcpp::Duration::from_seconds(timestamp_offset_);
    t.header.stamp = this->now();
    t.header.frame_id = "odom";
    t.child_frame_id = "gimbal_link";
    tf2::Quaternion q;
    q.setRPY(0, 0, multi_angle * M_PI / 180.0);
    t.transform.rotation = tf2::toMsg(q);
    tf_broadcaster_->sendTransform(t);

    std::chrono::steady_clock::time_point end_time =
        std::chrono::steady_clock::now();
    std::chrono::duration<double, std::milli> elapsed = end_time - start_time;
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                         "Angle: %.2f, Callback Time: %.3f ms", multi_angle,
                         elapsed.count());
}

void ControlNode::paramCallback(
    const rcl_interfaces::msg::ParameterEvent& event) {
    for (const auto& changed_param : event.changed_parameters) {
        if (changed_param.name == "max_speed") {
            max_speed_ = changed_param.value.integer_value;
            RCLCPP_INFO(this->get_logger(), "max_speed changed to %d",
                        max_speed_);
        }
    }
}

void ControlNode::declareParam() {
    this->declare_parameter<int>("max_speed", 50);
    max_speed_ = this->get_parameter("max_speed").as_int();
}
}  // namespace usb_can

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(usb_can::ControlNode)

#include "usb_can/control_node.h"

namespace usb_can {

ControlNode::ControlNode(const rclcpp::NodeOptions& options)
    : Node("control_node", options) {
    RCLCPP_INFO(this->get_logger(), "Start ControlNode!");

    // 1. 初始化CAN总线
    auto& can_bus = CanBus::getInstance();
    if (!can_bus.open(VCI_USBCAN1, 0, 0)) {
        RCLCPP_ERROR(this->get_logger(), "Failed to open CAN bus");
    }

    // 2. 配置CAN参数 (1Mbps)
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
    motor_yaw_->init();
    motor_yaw_->readStatus(status_yaw_);

    std::cout << "Motor1 - Temp: " << (int)status_yaw_.temperature
              << "°C, Speed: " << status_yaw_.speed << "dps"
              << " torque_current: " << status_yaw_.torque_current
              << " voltage: " << status_yaw_.voltage
              << " angle: " << status_yaw_.angle << std::endl;

    motor_yaw_->positionControl(0, 500);
    std::this_thread::sleep_for(std::chrono::milliseconds(1000));

    target_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "/target_angle", 10,
        std::bind(&ControlNode::controlCallback, this, std::placeholders::_1));
}

ControlNode::~ControlNode() {
    auto& can_bus = CanBus::getInstance();
    motor_yaw_->motorOff();
    can_bus.close();
    RCLCPP_INFO(this->get_logger(), "Shut down ControlNode!");
}

void ControlNode::controlCallback(const std_msgs::msg::Float32::SharedPtr msg) {
    RCLCPP_INFO(this->get_logger(), "Received target angle: %.2f", msg->data);
    int32_t position =
        static_cast<int32_t>(msg->data * 100);  // 转换为0.01度单位
    if (position > 18000 || position < -18000) {
        RCLCPP_ERROR(this->get_logger(), "Target angle out of range");
        return;
    } else {
        motor_yaw_->incrementalPositionControl(position, 50);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}

}  // namespace usb_can

#include "rclcpp_components/register_node_macro.hpp"

RCLCPP_COMPONENTS_REGISTER_NODE(usb_can::ControlNode)

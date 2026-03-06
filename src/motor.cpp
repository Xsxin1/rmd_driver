// motor.cpp
#include "rmd_driver/motor.h"

#include <cstring>
#include <iostream>

namespace motor {
using namespace can;

Motor::Motor(uint8_t motor_id)
    : motor_id_(motor_id), response_received_(false) {
    init();
}

Motor::~Motor() { CanBus::getInstance().unregisterCallback(getReplyID()); }

bool Motor::init() {
    // 注册回调
    CanBus::getInstance().registerCallback(
        getReplyID(),
        [this](const CanObject& frame) { this->handleResponse(frame); });
    return true;
}

/**
 * @brief 关闭电机输出，清除运行状态
 */
bool Motor::motorOff() {
    uint8_t data[8] = {0};
    return sendCommand(Command::MOTOR_OFF, data, 8);
}

/**
 * @brief 停止电机，保持当前位置不动（不受外力移动）
 */
bool Motor::motorStop() {
    uint8_t data[8] = {0};
    return sendCommand(Command::MOTOR_STOP, data, 8);
}

bool Motor::torqueControlSync(int16_t current) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::TORQUE_CONTROL);
    data[4] = static_cast<uint8_t>(current);
    data[5] = static_cast<uint8_t>(current >> 8);

    return sendCommandAndWait(Command::TORQUE_CONTROL, data, 8);
}

bool Motor::speedControlSync(int32_t speed, uint8_t max_torque) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::SPEED_CONTROL);
    data[1] = max_torque;
    data[4] = static_cast<uint8_t>(speed);
    data[5] = static_cast<uint8_t>(speed >> 8);
    data[6] = static_cast<uint8_t>(speed >> 16);
    data[7] = static_cast<uint8_t>(speed >> 24);

    return sendCommandAndWait(Command::SPEED_CONTROL, data, 8);
}

/**
 * @brief 位置控制
 * @param angle 目标角度 0.01度/位
 * @param max_speed 最大速度 1dps/位
 */
bool Motor::positionControlSync(int32_t angle, uint16_t max_speed) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::POSITION_CONTROL);
    data[2] = static_cast<uint8_t>(max_speed);
    data[3] = static_cast<uint8_t>(max_speed >> 8);
    data[4] = static_cast<uint8_t>(angle);
    data[5] = static_cast<uint8_t>(angle >> 8);
    data[6] = static_cast<uint8_t>(angle >> 16);
    data[7] = static_cast<uint8_t>(angle >> 24);

    return sendCommandAndWait(Command::POSITION_CONTROL, data, 8);
}

/**
 * @brief 位置控制
 * @param degree 目标角度 (-2147483648, 2147483647)度
 * @param max_speed 最大速度 1dps/位（0,65535）
 */
bool Motor::positionControlSync(float degree, uint16_t max_speed) {
    uint8_t data[8] = {0};
    int32_t angle = static_cast<int32_t>(degree * 100);  // 0.01度/位
    data[0] = static_cast<uint8_t>(Command::POSITION_CONTROL);
    data[2] = static_cast<uint8_t>(max_speed);
    data[3] = static_cast<uint8_t>(max_speed >> 8);
    data[4] = static_cast<uint8_t>(angle);
    data[5] = static_cast<uint8_t>(angle >> 8);
    data[6] = static_cast<uint8_t>(angle >> 16);
    data[7] = static_cast<uint8_t>(angle >> 24);

    return sendCommandAndWait(Command::POSITION_CONTROL, data, 8);
}

/**
 * @brief 位置控制
 * @param degree 目标角度 (-2147483648, 2147483647)度
 * @param max_speed 最大速度 1dps/位（0,65535）
 */
bool Motor::positionControlAsync(float degree, uint16_t max_speed) {
    uint8_t data[8] = {0};
    int32_t angle = static_cast<int32_t>(degree * 100);  // 0.01度/位
    data[0] = static_cast<uint8_t>(Command::POSITION_CONTROL);
    data[2] = static_cast<uint8_t>(max_speed);
    data[3] = static_cast<uint8_t>(max_speed >> 8);
    data[4] = static_cast<uint8_t>(angle);
    data[5] = static_cast<uint8_t>(angle >> 8);
    data[6] = static_cast<uint8_t>(angle >> 16);
    data[7] = static_cast<uint8_t>(angle >> 24);

    return sendCommand(Command::POSITION_CONTROL, data, 8);
}
bool Motor::positionControlAsync(int32_t angle, uint16_t max_speed) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::POSITION_CONTROL);
    data[2] = static_cast<uint8_t>(max_speed);
    data[3] = static_cast<uint8_t>(max_speed >> 8);
    data[4] = static_cast<uint8_t>(angle);
    data[5] = static_cast<uint8_t>(angle >> 8);
    data[6] = static_cast<uint8_t>(angle >> 16);
    data[7] = static_cast<uint8_t>(angle >> 24);

    return sendCommand(Command::POSITION_CONTROL, data, 8);
}

/**
 * @brief 增量位置控制
 * @param angle_increment 增量角度 0.01度/位
 * @param max_speed 最大速度 1dps/位
 */
bool Motor::incrementalPositionControlSync(int32_t angle_increment,
                                           uint16_t max_speed) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::INCREMENTAL_POSITION);
    data[2] = static_cast<uint8_t>(max_speed);
    data[3] = static_cast<uint8_t>(max_speed >> 8);
    data[4] = static_cast<uint8_t>(angle_increment);
    data[5] = static_cast<uint8_t>(angle_increment >> 8);
    data[6] = static_cast<uint8_t>(angle_increment >> 16);
    data[7] = static_cast<uint8_t>(angle_increment >> 24);

    return sendCommandAndWait(Command::INCREMENTAL_POSITION, data, 8);
}

bool Motor::readStatus(MotorStatus& status) {
    uint8_t data[8] = {0};
    if (!sendCommandAndWait(Command::READ_STATUS_2, data, 8)) {
        return false;
    }

    status = status_;
    return true;
}

bool Motor::readPID(PIDIndex index) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::READ_PID);
    data[1] = static_cast<uint8_t>(index);

    if (!sendCommandAndWait(Command::READ_PID, data, 8)) {
        return false;
    }

    return true;
}

bool Motor::readPIDs() {
    for (auto pid : allPIDIndices) {
        if (!readPID(pid)) {
            return false;
        }
    }
    return true;
}

void Motor::handleResponse(const CanObject& frame) {
    std::lock_guard<std::mutex> lock(response_mutex_);

    Command cmd = static_cast<Command>(frame.data[0]);

    switch (cmd) {
        // ============ PID参数读取 ============
        case Command::READ_PID: {
            // DATA[1]: 索引, DATA[4-7]: Float参数值
            PIDIndex index = static_cast<PIDIndex>(frame.data[1]);
            uint32_t int_value = frame.data[4] | (frame.data[5] << 8) |
                                 (frame.data[6] << 16) | (frame.data[7] << 24);
            float value;
            memcpy(&value, &int_value, sizeof(float));
            PIDs_[static_cast<int>(index)] = value;

            break;
        }

        // ============ 加速度读取 ============
        case Command::READ_ACCELERATION: {
            // DATA[1]: 索引, DATA[4-7]: int32_t加速度值(1dps/s)
            AccelIndex index = static_cast<AccelIndex>(frame.data[1]);
            int32_t accel = static_cast<int32_t>(
                frame.data[4] | (frame.data[5] << 8) | (frame.data[6] << 16) |
                (frame.data[7] << 24));
            break;
        }

        // ============ 编码器位置数据 ============
        case Command::READ_MULTI_POSITION: {
            // DATA[4-7]: int32_t 多圈编码器位置
            int32_t position = static_cast<int32_t>(
                frame.data[4] | (frame.data[5] << 8) | (frame.data[6] << 16) |
                (frame.data[7] << 24));
            multi_position_ = position;
            break;
        }

        case Command::READ_RAW_POSITION: {
            // DATA[4-7]: int32_t 原始编码器位置
            int32_t raw_position = static_cast<int32_t>(
                frame.data[4] | (frame.data[5] << 8) | (frame.data[6] << 16) |
                (frame.data[7] << 24));
            raw_position_ = raw_position;
            break;
        }

        case Command::READ_POSITION_OFFSET: {
            // DATA[4-7]: int32_t 编码器零偏
            int32_t offset = static_cast<int32_t>(
                frame.data[4] | (frame.data[5] << 8) | (frame.data[6] << 16) |
                (frame.data[7] << 24));
            position_offset_ = offset;
            break;
        }

        // ============ 单圈编码器 ============
        case Command::READ_SINGLE_ENCODER: {
            // DATA[2-3]: uint16_t 编码器位置
            // DATA[4-5]: uint16_t 编码器原始位置
            // DATA[6-7]: uint16_t 编码器零偏
            uint16_t encoder = frame.data[2] | (frame.data[3] << 8);
            uint16_t encoder_raw = frame.data[4] | (frame.data[5] << 8);
            uint16_t encoder_offset = frame.data[6] | (frame.data[7] << 8);
            single_encoder_.encoder = encoder;
            single_encoder_.encoder_raw = encoder_raw;
            single_encoder_.encoder_offset = encoder_offset;
            break;
        }

        // ============ 角度读取 ============
        case Command::READ_MULTI_ANGLE: {
            // DATA[4-7]: int32_t 多圈角度 (0.01°/LSB)
            int32_t angle_raw = static_cast<int32_t>(
                frame.data[4] | (frame.data[5] << 8) | (frame.data[6] << 16) |
                (frame.data[7] << 24));
            // 转换为度 (angle_raw * 0.01)
            multi_angle_ = static_cast<double>(angle_raw) * 0.01;
            break;
        }

        case Command::READ_SINGLE_ANGLE: {
            // DATA[6-7]: uint16_t 单圈角度 (0.01°/LSB, 0~35999)
            uint16_t circle_angle = frame.data[6] | (frame.data[7] << 8);
            // 转换为度 (circle_angle * 0.01)
            single_angle_ = static_cast<double>(circle_angle) * 0.01;
            break;
        }

        // ============ 电机状态1 - 温度、电压、错误 ============
        case Command::READ_STATUS_1: {
            // DATA[1]: int8_t 电机温度 (1℃/LSB)
            status_.temperature = static_cast<int8_t>(frame.data[1]);

            // DATA[2]: int8_t MOS温度 (1℃/LSB)
            int8_t mos_temp = static_cast<int8_t>(frame.data[2]);

            // DATA[3]: uint8_t 抱闸状态 (1=释放, 0=锁死)
            uint8_t brake_status = frame.data[3];

            // DATA[4-5]: uint16_t 电压 (0.1V/LSB)
            status_.voltage = frame.data[4] | (frame.data[5] << 8);

            // DATA[6-7]: uint16_t 错误状态标志
            status_.error_state = frame.data[6] | (frame.data[7] << 8);
            break;
        }

        // ============ 电机状态2 - 温度、电流、速度、角度============
        case Command::READ_STATUS_2: {
            // DATA[1]: int8_t 电机温度 (1℃/LSB)
            status_.temperature = static_cast<int8_t>(frame.data[1]);

            // DATA[2-3]: int16_t 转矩电流 (0.01A/LSB)
            status_.torque_current =
                static_cast<int16_t>(frame.data[2] | (frame.data[3] << 8));

            // DATA[4-5]: int16_t 电机输出轴转速 (1dps/LSB)
            status_.speed =
                static_cast<int16_t>(frame.data[4] | (frame.data[5] << 8));

            // DATA[6-7]: int16_t 电机输出轴角度 (1degree/LSB, ±32767)
            status_.angle =
                static_cast<int16_t>(frame.data[6] | (frame.data[7] << 8));
            break;
        }

        // ============ 电机状态3 - 温度、相电流 ============
        case Command::READ_STATUS_3: {
            // DATA[1]: int8_t 电机温度 (1℃/LSB)
            status_.temperature = static_cast<int8_t>(frame.data[1]);

            // DATA[2-3]: int16_t A相电流 (0.01A/LSB)
            int16_t phase_a_current =
                static_cast<int16_t>(frame.data[2] | (frame.data[3] << 8));

            // DATA[4-5]: int16_t B相电流 (0.01A/LSB)
            int16_t phase_b_current =
                static_cast<int16_t>(frame.data[4] | (frame.data[5] << 8));

            // DATA[6-7]: int16_t C相电流 (0.01A/LSB)
            int16_t phase_c_current =
                static_cast<int16_t>(frame.data[6] | (frame.data[7] << 8));
            break;
        }

        // ============ 控制命令响应 (返回状态2格式) ============
        case Command::TORQUE_CONTROL:
        case Command::SPEED_CONTROL:
        case Command::POSITION_CONTROL:
        case Command::SINGLE_CIRCLE_POSITION:
        case Command::INCREMENTAL_POSITION:
        case Command::FORCE_POSITION_CONTROL: {
            // 所有控制命令响应格式与READ_STATUS_2相同
            status_.temperature = static_cast<int8_t>(frame.data[1]);
            status_.torque_current =
                static_cast<int16_t>(frame.data[2] | (frame.data[3] << 8));
            status_.speed =
                static_cast<int16_t>(frame.data[4] | (frame.data[5] << 8));
            status_.angle =
                static_cast<int16_t>(frame.data[6] | (frame.data[7] << 8));
            break;
        }

        // ============ 系统命令 ============
        case Command::SYSTEM_MODE: {
            // DATA[7]: uint8_t 运行模式 (0x01=电流环, 0x02=速度环,
            // 0x03=位置环)
            run_mode = frame.data[7];
            break;
        }

        case Command::READ_RUNTIME: {
            // DATA[4-7]: uint32_t 系统运行时间 (ms)
            uint32_t runtime = frame.data[4] | (frame.data[5] << 8) |
                               (frame.data[6] << 16) | (frame.data[7] << 24);
            break;
        }

        case Command::READ_VERSION: {
            // DATA[4-7]: uint32_t 软件版本日期 (YYYYMMDD格式)
            uint32_t version_date = frame.data[4] | (frame.data[5] << 8) |
                                    (frame.data[6] << 16) |
                                    (frame.data[7] << 24);
            break;
        }

        case Command::READ_MODEL: {
            // DATA[1-7]: 7个ASCII字符，电机型号
            char model[8] = {0};
            std::memcpy(model, &frame.data[1], 7);
            break;
        }

        // ============ 写入命令确认 ============
        case Command::WRITE_PID_RAM: {
            int32_t angle_raw = static_cast<int32_t>(
                frame.data[4] | (frame.data[5] << 8) | (frame.data[6] << 16) |
                (frame.data[7] << 24));
            float pid_value;
            memcpy(&pid_value, &angle_raw, sizeof(float));
            std::cout << magic_enum::enum_name(
                             static_cast<PIDIndex>(frame.data[1]))
                      << " updated to " << pid_value << " in RAM" << std::endl;
            break;
        }
        case Command::WRITE_PID_ROM:
        case Command::WRITE_ACCELERATION:
        case Command::WRITE_ZERO_POINT:
        case Command::SET_CURRENT_AS_ZERO:
        case Command::SET_TIMEOUT:
        case Command::FUNCTION_CONTROL:

            break;

        // ============ 电机控制确认 ============
        case Command::MOTOR_OFF:
        case Command::MOTOR_STOP:
        case Command::SYSTEM_RESET:
        case Command::BRAKE_RELEASE:
        case Command::BRAKE_LOCK:
            // 简单确认命令
            break;

        default:
            std::cerr << "Motor " << (int)motor_id_
                      << ": Unknown command response 0x" << std::hex
                      << static_cast<int>(cmd) << std::dec << std::endl;
            break;
    }

    // 保存原始响应帧，供外部查询
    if (last_command_ == cmd) {
        response_received_.store(true);
        response_cv_.notify_one();
    }
}

bool Motor::writePIDToRAM(PIDIndex index, float value) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::WRITE_PID_RAM);  // 0x31
    data[1] = static_cast<uint8_t>(index);
    uint32_t int_value;
    memcpy(&int_value, &value, sizeof(float));
    data[4] = static_cast<uint8_t>(int_value);
    data[5] = static_cast<uint8_t>(int_value >> 8);
    data[6] = static_cast<uint8_t>(int_value >> 16);
    data[7] = static_cast<uint8_t>(int_value >> 24);

    if (!sendCommandAndWait(Command::WRITE_PID_RAM, data, 8, 500)) {
        std::cerr << "Motor " << (int)motor_id_ << ": writePIDToRAM TIMEOUT"
                  << std::endl;
        return false;
    }

    PIDs_[static_cast<int>(index)] = value;  // 更新本地缓存
    std::cout << "Motor " << (int)motor_id_ << ": PID " << (int)index
              << " written to RAM: " << value << std::endl;
    return true;
}

bool Motor::writePIDToROM(PIDIndex index, float value) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::WRITE_PID_ROM);  // 0x32
    data[1] = static_cast<uint8_t>(index);
    uint32_t int_value;
    memcpy(&int_value, &value, sizeof(float));
    data[4] = static_cast<uint8_t>(int_value);
    data[5] = static_cast<uint8_t>(int_value >> 8);
    data[6] = static_cast<uint8_t>(int_value >> 16);
    data[7] = static_cast<uint8_t>(int_value >> 24);
    if (!sendCommandAndWait(Command::WRITE_PID_ROM, data, 8)) {
        std::cerr << "Motor " << (int)motor_id_ << ": writePIDToROM TIMEOUT"
                  << std::endl;
        return false;
    }
    PIDs_[static_cast<int>(index)] = value;  // 更新本地缓存
    std::cout << "Motor " << (int)motor_id_ << ": PID " << (int)index
              << " written to ROM: " << value << std::endl;
    return true;
}

// ============ 读取多圈编码器位置 ============
bool Motor::readMultiTurnPosition(int32_t& position) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::READ_MULTI_POSITION);  // 0x92

    if (!sendCommandAndWait(Command::READ_MULTI_POSITION, data, 8)) {
        std::cerr << "Motor " << (int)motor_id_
                  << ": readMultiTurnPosition TIMEOUT" << std::endl;
        return false;
    }

    position = multi_position_;
    return true;
}

bool Motor::requestMultiTurnPosition() {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::READ_MULTI_POSITION);  // 0x92

    return sendCommand(Command::READ_MULTI_POSITION, data, 8);
}

// ============ 读取原始编码器位置 ============
bool Motor::readRawPosition(int32_t& raw_position) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::READ_RAW_POSITION);  // 0x94

    if (!sendCommandAndWait(Command::READ_RAW_POSITION, data, 8)) {
        std::cerr << "Motor " << (int)motor_id_ << ": readRawPosition TIMEOUT"
                  << std::endl;
        return false;
    }

    raw_position = raw_position_;
    return true;
}

// ============ 读取编码器零偏 ============
bool Motor::readPositionOffset(int32_t& offset) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::READ_POSITION_OFFSET);  // 0x95

    if (!sendCommandAndWait(Command::READ_POSITION_OFFSET, data, 8)) {
        std::cerr << "Motor " << (int)motor_id_
                  << ": readPositionOffset TIMEOUT" << std::endl;
        return false;
    }

    offset = position_offset_;
    return true;
}

// ============ 读取单圈编码器 ============
bool Motor::readSingleEncoder(SingleEncoderData& data) {
    uint8_t cmd_data[8] = {0};
    cmd_data[0] = static_cast<uint8_t>(Command::READ_SINGLE_ENCODER);  // 0x90

    if (!sendCommandAndWait(Command::READ_SINGLE_ENCODER, cmd_data, 8)) {
        std::cerr << "Motor " << (int)motor_id_ << ": readSingleEncoder TIMEOUT"
                  << std::endl;
        return false;
    }

    data = single_encoder_;
    return true;
}

// ============ 读取多圈角度 ============
bool Motor::readMultiTurnAngle(double& angle) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::READ_MULTI_ANGLE);  // 0x93

    if (!sendCommandAndWait(Command::READ_MULTI_ANGLE, data, 8)) {
        std::cerr << "Motor " << (int)motor_id_
                  << ": readMultiTurnAngle TIMEOUT" << std::endl;
        return false;
    }

    angle = multi_angle_;
    return true;
}

bool Motor::requestMultiTurnAngle() {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::READ_MULTI_ANGLE);  // 0x93

    return sendCommand(Command::READ_MULTI_ANGLE, data, 8);
}

// ============ 读取单圈角度 ============
bool Motor::readSingleCircleAngle(double& angle) {
    uint8_t data[8] = {0};
    data[0] =
        static_cast<uint8_t>(Command::READ_SINGLE_ANGLE);  // 0x94 (需确认)

    if (!sendCommandAndWait(Command::READ_SINGLE_ANGLE, data, 8)) {
        std::cerr << "Motor " << (int)motor_id_
                  << ": readSingleCircleAngle TIMEOUT" << std::endl;
        return false;
    }

    angle = single_angle_;
    return true;
}

// ============ 写入编码器零点到ROM ============
bool Motor::writeEncoderZeroToROM(uint32_t offset) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::WRITE_ZERO_POINT);  // 0x91
    data[4] = static_cast<uint8_t>(offset);
    data[5] = static_cast<uint8_t>(offset >> 8);
    data[6] = static_cast<uint8_t>(offset >> 16);
    data[7] = static_cast<uint8_t>(offset >> 24);

    if (!sendCommandAndWait(Command::WRITE_ZERO_POINT, data, 8)) {
        std::cerr << "Motor " << (int)motor_id_
                  << ": writeEncoderZeroToROM TIMEOUT" << std::endl;
        return false;
    }

    std::cout << "Motor " << (int)motor_id_
              << ": Encoder zero written to ROM: " << offset << std::endl;
    return true;
}

bool Motor::setCurrentAsEncoderZero() {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::SET_CURRENT_AS_ZERO);  // 0x19

    if (!sendCommandAndWait(Command::SET_CURRENT_AS_ZERO, data, 8)) {
        std::cerr << "Motor " << (int)motor_id_
                  << ": setCurrentAsEncoderZero TIMEOUT" << std::endl;
        return false;
    }

    std::cout << "Motor " << (int)motor_id_
              << ": Current position set as encoder zero" << std::endl;
    return true;
}

bool Motor::setActiveReplyAngle(bool enable, uint16_t cycle_10ms = 1) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::ACTIVE_REPLY);  // 0xB6
    data[1] = 0x92;
    data[2] = uint8_t(enable ? 1 : 0);
    data[3] = static_cast<uint8_t>(cycle_10ms);
    data[4] = static_cast<uint8_t>(cycle_10ms >> 8);
    return sendCommand(Command::ACTIVE_REPLY, data, 8);
}

bool Motor::setActiveReplyState(bool enable, uint16_t cycle_10ms = 1) {
    uint8_t data[8] = {0};
    data[0] = static_cast<uint8_t>(Command::ACTIVE_REPLY);  // 0xB6
    data[1] = 0x9C;
    data[2] = uint8_t(enable ? 1 : 0);
    data[3] = static_cast<uint8_t>(cycle_10ms);
    data[4] = static_cast<uint8_t>(cycle_10ms >> 8);
    return sendCommand(Command::ACTIVE_REPLY, data, 8);
}

// ============ 发送命令 ============
bool Motor::sendCommand(Command cmd, const uint8_t* data, size_t len) {
    CanObject frame;
    frame.id = getSendID();
    frame.remoteFlag = false;
    frame.dataLen = 8;
    frame.data[0] = static_cast<uint8_t>(cmd);
    std::memcpy(frame.data + 1, data + 1, 7);

    return CanBus::getInstance().send(frame);
}

bool Motor::sendCommandAndWait(Command cmd, const uint8_t* data, size_t len,
                               uint32_t timeout_ms) {
    std::unique_lock<std::mutex> lock(response_mutex_);
    response_received_.store(false);
    last_command_ = cmd;

    if (!sendCommand(cmd, data, len)) {
        return false;
    }

    return response_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                                 [this] { return response_received_.load(); });
}

// todo:创建消息队列，批量发送命令以提高效率
bool Motor::sendCommandToAll(Command cmd, const uint8_t* data, size_t len) {
    std::vector<CanObject> frames;
    frames.reserve(CanBus::getInstance().callbacks_.size());

    for (const auto& pair : CanBus::getInstance().callbacks_) {
        uint32_t id = pair.first - 0x100;
        CanObject frame;
        frame.id = id;
        frame.externFlag = false;
        frame.remoteFlag = false;
        frame.dataLen = 8;
        frame.data[0] = static_cast<uint8_t>(cmd);
        std::memcpy(frame.data + 1, data + 1, 7);

        frames.push_back(frame);
    }

    if (frames.empty()) {
        return true;
    }

    UINT sent = CanBus::getInstance().sendBatch(frames.data(), frames.size());
    return sent == frames.size();
}

}  // namespace motor
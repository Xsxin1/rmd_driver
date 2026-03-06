// motor.h
#pragma once
#include <atomic>
#include <chrono>
#include <condition_variable>

#include "rmd_driver/can_bus.h"
#include "rmd_driver/motor_types.h"

namespace motor {

class Motor {
   public:
    Motor(uint8_t motor_id);

    // 禁止复制
    Motor(const Motor&) = delete;
    Motor& operator=(const Motor&) = delete;
    ~Motor();

    bool init();

    // 基本控制
    bool motorOff();
    bool motorStop();
    bool resetMotor();

    // PID参数
    bool readPID(PIDIndex index);
    bool readPIDs();
    bool writePIDToRAM(PIDIndex index, float value);
    bool writePIDToROM(PIDIndex index, float value);
    inline float getPID(PIDIndex index) {
        return PIDs_[static_cast<int>(index)];
    }

    inline float getPID(int index) { return PIDs_[index]; }

    // // 加速度参数
    // bool readAcceleration(AccelIndex index, int32_t& value);
    // bool writeAcceleration(AccelIndex index, int32_t value);

    // // 位置控制
    // bool readMultiPosition(int32_t& position);
    // bool setZeroPoint(int32_t encoder_value);
    // bool setCurrentAsZero();

    // 运动控制
    bool torqueControlSync(int16_t current);  // 0.01A
    bool speedControlSync(int32_t speed,
                          uint8_t max_torque = 0);  // 0.01dps
    bool positionControlSync(int32_t angle, uint16_t max_speed);
    bool positionControlSync(float degree, uint16_t max_speed);
    bool positionControlAsync(int32_t angle, uint16_t max_speed);
    bool positionControlAsync(float degree, uint16_t max_speed);
    bool incrementalPositionControlSync(int32_t angle_increment,
                                        uint16_t max_speed);
    bool forcePositionControl(int32_t angle, uint16_t max_speed,
                              uint8_t max_torque);

    // 状态读取
    bool readStatus(MotorStatus& status);
    bool readEncoder();
    inline float readMultiAngle() {
        std::lock_guard<std::mutex> lock(response_mutex_);
        return static_cast<float>(multi_angle_);
    }

    // 获取当前状态
    const MotorStatus& getStatus() const { return status_; }
    uint8_t getMotorID() const { return motor_id_; }

    // 编码器位置读取
    /**
     * @brief 读取多圈编码器当前脉冲数（raw+offset）
     * @param position 脉冲数 (32bit:-2147483648~2147483647)
     * @return true 读取成功，false 读取失败
     */
    bool readMultiTurnPosition(int32_t& position);

    bool requestMultiTurnPosition();

    /**
     * @brief 读取多圈编码器原始脉冲数（raw+offset）
     * @param raw_position 脉冲数 (32bit:-2147483648~2147483647)
     * @return true 读取成功，false 读取失败
     */
    bool readRawPosition(int32_t& raw_position);

    /**
     * @brief 读取多圈编码器脉冲数偏置
     * @param offset 脉冲数 (32bit:-2147483648~2147483647)
     * @return true 读取成功，false 读取失败
     */
    bool readPositionOffset(int32_t& offset);

    // 读取单圈编码器数据
    struct SingleEncoderData {
        uint16_t encoder;         // 编码器位置（0~35999）0.01°/LSB
        uint16_t encoder_raw;     // 编码器原始位置（0~35999）0.01°/LSB
        uint16_t encoder_offset;  // 编码器零偏（0~35999）0.01°/LSB
    };
    bool readSingleEncoder(SingleEncoderData& data);

    // ============ 角度读取 ============

    // 读取多圈角度 (0.01°/LSB)
    bool readMultiTurnAngle(double& angle);
    bool requestMultiTurnAngle();

    // 读取单圈角度 (0.01°/LSB, 0~35999 -> 0~359.99°)
    bool readSingleCircleAngle(double& angle);

    // ============ 编码器零点设置 ============

    // 写入编码器零点到ROM
    bool writeEncoderZeroToROM(uint32_t offset);

    // 将当前位置设为编码器零点(写入到ROM)
    bool setCurrentAsEncoderZero();
    static bool sendCommandToAll(Command cmd, const uint8_t* data, size_t len);

    bool setActiveReplyAngle(bool enable, uint16_t cycle_10ms);
    bool setActiveReplyState(bool enable, uint16_t cycle_10ms);

   private:
    void handleResponse(const CanObject& frame);
    bool sendCommand(Command cmd, const uint8_t* data, size_t len);
    bool sendCommandAndWait(Command cmd, const uint8_t* data, size_t len,
                            uint32_t timeout_ms = 500);

    uint32_t getSendID() const { return 0x140 + motor_id_; }
    uint32_t getReplyID() const { return 0x240 + motor_id_; }

    uint8_t motor_id_;
    MotorStatus status_;
    uint8_t run_mode;
    float PIDs_[9];  // 1:currentKP 2:currentKI 4:speedKP 5:speedKI 7:positionKP
                     // 8:positionKI 9:positionKD
    std::mutex response_mutex_;
    std::condition_variable response_cv_;
    std::atomic<bool> response_received_;

    Command last_command_;

    // 编码器数据缓存(32bit:-2147483648~2147483647)
    int32_t multi_position_ = 0;  // raw_pulses+offset
    int32_t raw_position_ = 0;
    int32_t position_offset_ = 0;
    SingleEncoderData single_encoder_;
    double multi_angle_ = 0.0;
    double single_angle_ = 0.0;
};

}  // namespace motor
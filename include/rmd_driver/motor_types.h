// motor_types.h
#pragma once
#include <cstdint>

#include "magic_enum.hpp"

namespace motor {

// 电机命令码
enum class Command : uint8_t {
    READ_PID = 0x30,
    WRITE_PID_RAM = 0x31,
    WRITE_PID_ROM = 0x32,
    READ_ACCELERATION = 0x42,
    WRITE_ACCELERATION = 0x43,
    READ_MULTI_POSITION = 0x60,
    READ_RAW_POSITION = 0x61,
    READ_POSITION_OFFSET = 0x62,
    WRITE_ZERO_POINT = 0x63,
    SET_CURRENT_AS_ZERO = 0x64,
    READ_SINGLE_ENCODER = 0x90,
    READ_MULTI_ANGLE = 0x92,
    READ_SINGLE_ANGLE = 0x94,
    READ_STATUS_1 = 0x9A,
    READ_STATUS_2 = 0x9C,
    READ_STATUS_3 = 0x9D,
    MOTOR_OFF = 0x80,
    MOTOR_STOP = 0x81,
    TORQUE_CONTROL = 0xA1,
    SPEED_CONTROL = 0xA2,
    POSITION_CONTROL = 0xA4,
    SINGLE_CIRCLE_POSITION = 0xA6,
    INCREMENTAL_POSITION = 0xA8,
    FORCE_POSITION_CONTROL = 0xA9,
    SYSTEM_MODE = 0x70,
    SYSTEM_RESET = 0x76,
    BRAKE_RELEASE = 0x77,
    BRAKE_LOCK = 0x78,
    READ_RUNTIME = 0xB1,
    READ_VERSION = 0xB2,
    SET_TIMEOUT = 0xB3,
    SET_BAUDRATE = 0xB4,
    READ_MODEL = 0xB5,
    ACTIVE_REPLY = 0xB6,
    FUNCTION_CONTROL = 0x20
};

// PID参数索引
enum class PIDIndex : uint8_t {
    CURRENT_KP = 0x01,
    CURRENT_KI = 0x02,
    SPEED_KP = 0x04,
    SPEED_KI = 0x05,
    POSITION_KP = 0x07,
    POSITION_KI = 0x08,
    POSITION_KD = 0x09
};

constexpr PIDIndex allPIDIndices[] = {
    PIDIndex::CURRENT_KP, PIDIndex::CURRENT_KI,  PIDIndex::SPEED_KP,
    PIDIndex::SPEED_KI,   PIDIndex::POSITION_KP, PIDIndex::POSITION_KI,
    PIDIndex::POSITION_KD};

// 加速度索引
enum class AccelIndex : uint8_t {
    POSITION_ACCEL = 0x00,
    POSITION_DECEL = 0x01,
    SPEED_ACCEL = 0x02,
    SPEED_DECEL = 0x03
};

// 电机状态
struct MotorStatus {
    int8_t temperature;
    int16_t torque_current;  // resolution: 0.01A
    int16_t speed;           // resolution: 1dps
    int16_t angle;           // resolution: 1degree
    uint16_t voltage;        // resolution: 0.1V
    uint16_t error_state;

    MotorStatus()
        : temperature(0),
          torque_current(0),
          speed(0),
          angle(0),
          voltage(0),
          error_state(0) {}
};

// 电机错误标志
enum class ErrorFlag : uint16_t {
    MOTOR_STALL = 0x0002,
    LOW_VOLTAGE = 0x0004,
    OVER_VOLTAGE = 0x0008,
    OVER_CURRENT = 0x0010,
    POWER_LIMIT = 0x0040,
    OVER_SPEED = 0x0100,
    OVER_TEMP = 0x0800,
    MOTOR_TEMP = 0x1000,
    ENCODER_CALIB_ERROR = 0x2000,
    ENCODER_DATA_ERROR = 0x4000
};

}  // namespace motor
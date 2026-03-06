// can_bus.cpp
#include "rmd_driver/can_bus.h"

#include <chrono>

namespace can {

CanBus::CanBus()
    : device_type_(VCI_USBCAN1),
      device_index_(0),
      can_channel_(0),
      is_open_(false),
      is_running_(false) {}

CanBus::~CanBus() { close(); }

bool CanBus::open(DWORD device_type, DWORD device_index, DWORD can_channel) {
    if (is_open_) {
        std::cerr << "CAN bus already opened" << std::endl;
        return false;
    }

    device_type_ = device_type;
    device_index_ = device_index;
    can_channel_ = can_channel;

    // 打开设备
    DWORD result = VCI_OpenDevice(device_type_, device_index_, 0);
    if (result != STATUS_OK) {
        std::cerr << "Failed to open CAN device, error: " << result
                  << std::endl;
        return false;
    }

    std::cout << "CAN device opened successfully" << std::endl;
    is_open_ = true;
    return true;
}

void CanBus::close() {
    if (!is_open_) return;

    // 停止接收线程
    is_running_ = false;
    if (receive_thread_.joinable()) {
        receive_thread_.join();
    }

    // 停止CAN通道
    VCI_ResetCAN(device_type_, device_index_, can_channel_);

    // 关闭设备
    VCI_CloseDevice(device_type_, device_index_);

    is_open_ = false;
    std::cout << "CAN device closed" << std::endl;
}

bool CanBus::init(const InitConfig& config) {
    if (!is_open_) {
        std::cerr << "Device not opened" << std::endl;
        return false;
    }

    DWORD result = VCI_InitCAN(device_type_, device_index_, can_channel_,
                               const_cast<InitConfig*>(&config));

    if (result != STATUS_OK) {
        std::cerr << "Failed to initialize CAN channel" << std::endl;
        return false;
    }

    std::cout << "CAN channel initialized" << std::endl;
    return true;
}

bool CanBus::start() {
    if (!is_open_) {
        std::cerr << "Device not opened" << std::endl;
        return false;
    }
    if (is_running_) {
        std::cerr << "CAN channel already started" << std::endl;
        return false;
    }

    // 启动CAN通道
    DWORD result = VCI_StartCAN(device_type_, device_index_, can_channel_);
    if (result != STATUS_OK) {
        std::cerr << "Failed to start CAN channel" << std::endl;
        return false;
    }

    // 启动接收线程
    is_running_ = true;
    receive_thread_ = std::thread(&CanBus::receiveThread, this);

    std::cout << "CAN channel started" << std::endl;
    return true;
}

bool CanBus::stop() {
    if (!is_open_) return false;

    is_running_ = false;
    if (receive_thread_.joinable()) {
        receive_thread_.join();
    }

    DWORD result = VCI_ResetCAN(device_type_, device_index_, can_channel_);
    return result == STATUS_OK;
}

// 执行一次1ms
bool CanBus::send(const CanObject& frame) {
    if (!is_open_ || !is_running_) {
        std::cerr << "CAN bus not ready" << std::endl;
        return false;
    }

    std::lock_guard<std::mutex> lock(send_mutex_);

    CanObject send_frame = frame;
    ULONG result =
        VCI_Transmit(device_type_, device_index_, can_channel_, &send_frame, 1);

    if (result != 1) {
        std::cerr << "Failed to send CAN frame, ID: 0x" << std::hex << frame.id
                  << std::dec << std::endl;
        return false;
    }

    return true;
}

UINT CanBus::sendBatch(const CanObject* frames, UINT count) {
    if (!is_open_ || !is_running_) {
        return 0;
    }

    std::lock_guard<std::mutex> lock(send_mutex_);

    ULONG result = VCI_Transmit(device_type_, device_index_, can_channel_,
                                const_cast<CanObject*>(frames), count);
    return result;
}

void CanBus::registerCallback(UINT can_id, CanMessageCallback callback) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    callbacks_[can_id] = callback;
    std::cout << "Registered callback for CAN ID: 0x" << std::hex << can_id
              << std::dec << std::endl;
}

void CanBus::unregisterCallback(UINT can_id) {
    std::lock_guard<std::mutex> lock(callback_mutex_);
    callbacks_.erase(can_id);
    std::cout << "Unregistered callback for CAN ID: 0x" << std::hex << can_id
              << std::dec << std::endl;
}

bool CanBus::clearBuffer() {
    if (!is_open_) return false;

    DWORD result = VCI_ClearBuffer(device_type_, device_index_, can_channel_);
    return result == STATUS_OK;
}

UINT CanBus::getReceiveCount() const {
    if (!is_open_) return 0;

    return VCI_GetReceiveNum(device_type_, device_index_, can_channel_);
}

bool CanBus::readBoardInfo(BoardInfo& info) {
    if (!is_open_) return false;

    DWORD result = VCI_ReadBoardInfo(device_type_, device_index_, &info);
    return result == STATUS_OK;
}

bool CanBus::readCanStatus(CanStatus& status) {
    if (!is_open_) return false;

    DWORD result =
        VCI_ReadCANStatus(device_type_, device_index_, can_channel_, &status);
    return result == STATUS_OK;
}

bool CanBus::readErrorInfo(ErrorInfo& error) {
    if (!is_open_) return false;

    DWORD result =
        VCI_ReadErrInfo(device_type_, device_index_, can_channel_, &error);
    return result == STATUS_OK;
}

// ?? 接受的延时与缓冲机制不懂
void CanBus::receiveThread() {
    // can理论上7000hz
    CanObject frames[50];  // 批量接收缓冲区

    std::cout << "Receive thread started" << std::endl;

    while (is_running_) {
        // 接收CAN帧，等待1ms，1000hz
        ULONG count = VCI_Receive(device_type_, device_index_, can_channel_,
                                  frames, 50, 1);
        // std::cout << "Received " << count << " frames" << std::endl;

        if (count > 0) {
            for (ULONG i = 0; i < count; ++i) {
                processReceivedFrame(frames[i]);
            }
        }
    }

    std::cout << "Receive thread stopped" << std::endl;
}

void CanBus::processReceivedFrame(const CanObject& frame) {
    CanMessageCallback callback;
    {
        std::lock_guard<std::mutex> lock(callback_mutex_);

        auto it = callbacks_.find(frame.id);
        if (it != callbacks_.end()) {
            callback = it->second;
        }
    }
    if (callback) {
        callback(frame);  // 无锁调用
    }
}

}  // namespace can
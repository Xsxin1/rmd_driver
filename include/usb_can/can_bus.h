// can_bus.h
#pragma once
#include <atomic>
#include <condition_variable>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <thread>
#include <unordered_map>

#include "usb_can/controlcan.h"

namespace motor {

// CAN消息回调类型
using CanMessageCallback = std::function<void(const CanObject&)>;

class CanBus {
   public:
    // 获取单例
    static CanBus& getInstance() {
        static CanBus instance;
        return instance;
    }

    // 禁止拷贝和赋值
    CanBus(const CanBus&) = delete;
    CanBus& operator=(const CanBus&) = delete;

    // 打开设备
    bool open(DWORD device_type, DWORD device_index, DWORD can_channel);

    // 关闭设备
    void close();

    // 检查是否打开
    bool isOpen() const { return is_open_; }

    // 初始化CAN通道
    bool init(const InitConfig& config);

    // 启动CAN通道
    bool start();

    // 停止CAN通道
    bool stop();

    // 发送CAN帧（非阻塞）
    bool send(const CanObject& frame);

    // 批量发送
    UINT sendBatch(const CanObject* frames, UINT count);

    // 注册接收回调 (根据CAN ID)
    void registerCallback(UINT can_id, CanMessageCallback callback);

    // 注销回调
    void unregisterCallback(UINT can_id);

    // 清除接收缓冲区
    bool clearBuffer();

    // 获取接收帧数量
    UINT getReceiveCount() const;

    // 读取设备信息
    bool readBoardInfo(BoardInfo& info);

    // 读取CAN状态
    bool readCanStatus(CanStatus& status);

    // 读取错误信息
    bool readErrorInfo(ErrorInfo& error);

   private:
    CanBus();
    ~CanBus();

    // 接收线程函数
    void receiveThread();

    // 处理接收到的帧
    void processReceivedFrame(const CanObject& frame);

    // 设备参数
    DWORD device_type_;
    DWORD device_index_;
    DWORD can_channel_;

    // 状态标志
    std::atomic<bool> is_open_;
    std::atomic<bool> is_running_;

    // 线程和同步
    std::thread receive_thread_;
    std::mutex send_mutex_;
    std::mutex callback_mutex_;

    // 回调映射表 (CAN ID -> 回调函数)
    std::unordered_map<UINT, CanMessageCallback> callbacks_;
};

}  // namespace motor
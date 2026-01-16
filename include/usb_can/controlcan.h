#ifndef CONTROLCAN_H
#define CONTROLCAN_H

#include <cstring>

// 接口卡类型定义
#define VCI_PCI5121 1
#define VCI_PCI9810 2
#define VCI_USBCAN1 3
#define VCI_USBCAN2 4
#define VCI_PCI9820 5
#define VCI_CAN232 6
#define VCI_PCI5110 7
#define VCI_CANLite 8
#define VCI_ISA9620 9
#define VCI_ISA5420 10

// CAN错误码
#define ERR_CAN_OVERFLOW 0x0001  // CAN控制器内部FIFO溢出
#define ERR_CAN_ERRALARM 0x0002  // CAN控制器错误报警
#define ERR_CAN_PASSIVE 0x0004   // CAN控制器消极错误
#define ERR_CAN_LOSE 0x0008      // CAN控制器仲裁丢失
#define ERR_CAN_BUSERR 0x0010    // CAN控制器总线错误

// 通用错误码
#define ERR_DEVICEOPENED 0x0100    // 设备已经打开
#define ERR_DEVICEOPEN 0x0200      // 打开设备错误
#define ERR_DEVICENOTOPEN 0x0400   // 设备没有打开
#define ERR_BUFFEROVERFLOW 0x0800  // 缓冲区溢出
#define ERR_DEVICENOTEXIST 0x1000  // 此设备不存在
#define ERR_LOADKERNELDLL 0x2000   // 装载动态库失败
#define ERR_CMDFAILED 0x4000       // 执行命令失败错误码
#define ERR_BUFFERCREATE 0x8000    // 内存不足

// 函数调用返回状态值
#define STATUS_OK 1
#define STATUS_ERR 0

#define USHORT unsigned short int
#define BYTE unsigned char
#define CHAR char
#define UCHAR unsigned char
#define UINT unsigned int
#define DWORD unsigned int
#define PVOID void*
#define ULONG unsigned int
#define INT int
#define UINT32 UINT
#define LPVOID void*
#define BOOL BYTE
#define TRUE 1
#define FALSE 0

// 1. ZLGCAN系列接口卡信息的数据类型
struct BoardInfo {
    USHORT hardwareVersion;
    USHORT firmwareVersion;
    USHORT driverVersion;
    USHORT interfaceVersion;
    USHORT irqNumber;
    BYTE canNumber;
    char serialNumber[20];
    char hardwareType[40];
    USHORT reserved[4];

    // 构造函数
    BoardInfo() { clear(); }

    // 清空数据
    void clear() {
        hardwareVersion = 0;
        firmwareVersion = 0;
        driverVersion = 0;
        interfaceVersion = 0;
        irqNumber = 0;
        canNumber = 0;
        std::memset(serialNumber, 0, sizeof(serialNumber));
        std::memset(hardwareType, 0, sizeof(hardwareType));
        std::memset(reserved, 0, sizeof(reserved));
    }
};

// 2. CAN信息帧的数据类型
struct CanObject {
    UINT id;
    UINT timestamp;
    BYTE timeFlag;
    BYTE sendType;
    BYTE remoteFlag;  // 是否是远程帧
    BYTE externFlag;  // 是否是扩展帧
    BYTE dataLen;
    BYTE data[8];
    BYTE reserved[3];

    // 构造函数
    CanObject() { clear(); }

    // 清空数据
    void clear() {
        id = 0;
        timestamp = 0;
        timeFlag = 0;
        sendType = 0;
        remoteFlag = 0;
        externFlag = 0;
        dataLen = 0;
        std::memset(data, 0, sizeof(data));
        std::memset(reserved, 0, sizeof(reserved));
    }

    // 设置数据
    void setData(const BYTE* newData, BYTE length) {
        dataLen = (length > 8) ? 8 : length;
        if (newData && length > 0) {
            std::memcpy(data, newData, dataLen);
        }
    }
};

// 3. CAN控制器状态的数据类型
struct CanStatus {
    UCHAR errorInterrupt;
    UCHAR registerMode;
    UCHAR registerStatus;
    UCHAR registerALCapture;
    UCHAR registerECCapture;
    UCHAR registerEWLimit;
    UCHAR registerRECounter;
    UCHAR registerTECounter;
    DWORD reserved;

    // 构造函数
    CanStatus() { clear(); }

    // 清空数据
    void clear() {
        errorInterrupt = 0;
        registerMode = 0;
        registerStatus = 0;
        registerALCapture = 0;
        registerECCapture = 0;
        registerEWLimit = 0;
        registerRECounter = 0;
        registerTECounter = 0;
        reserved = 0;
    }
};

// 4. 错误信息的数据类型
struct ErrorInfo {
    UINT errorCode;
    BYTE passiveErrorData[3];
    BYTE arbitrationLostErrorData;

    // 构造函数
    ErrorInfo() { clear(); }

    // 清空数据
    void clear() {
        errorCode = 0;
        std::memset(passiveErrorData, 0, sizeof(passiveErrorData));
        arbitrationLostErrorData = 0;
    }
};

// 5. 初始化CAN的数据类型
struct InitConfig {
    DWORD acceptanceCode;
    DWORD acceptanceMask;
    DWORD reserved;
    UCHAR filter;
    UCHAR timing0;
    UCHAR timing1;
    UCHAR mode;

    // 构造函数
    InitConfig() { clear(); }

    // 清空数据
    void clear() {
        acceptanceCode = 0;
        acceptanceMask = 0xFFFFFFFF;
        reserved = 0;
        filter = 0;
        timing0 = 0;
        timing1 = 0;
        mode = 0;
    }

    // 设置标准波特率
    void setStandardBaudrate(DWORD baudrate) {
        // 这里可以添加常用的波特率设置
        // 例如：1000k, 800k, 500k, 250k, 125k, 100k, 50k, 20k, 10k
        switch (baudrate) {
            case 1000000:  // 1000k
                timing0 = 0x00;
                timing1 = 0x14;
                break;
            case 500000:  // 500k
                timing0 = 0x00;
                timing1 = 0x1C;
                break;
            case 250000:  // 250k
                timing0 = 0x01;
                timing1 = 0x1C;
                break;
            case 125000:  // 125k
                timing0 = 0x03;
                timing1 = 0x1C;
                break;
            case 100000:  // 100k
                timing0 = 0x04;
                timing1 = 0x1C;
                break;
            case 50000:  // 50k
                timing0 = 0x09;
                timing1 = 0x1C;
                break;
                // 可根据需要添加更多波特率
        }
    }
};

// CAN设备类
class CanDevice {
   public:
    virtual ~CanDevice() = default;

    virtual bool open(DWORD deviceIndex) = 0;
    virtual bool close() = 0;
    virtual bool init(DWORD canIndex, const InitConfig& config) = 0;
    virtual bool start(DWORD canIndex) = 0;
    virtual bool reset(DWORD canIndex) = 0;
    virtual bool readBoardInfo(BoardInfo& info) = 0;
    virtual bool readErrorInfo(DWORD canIndex,
                               ErrorInfo& errorInfo) = 0;
    virtual bool readCanStatus(DWORD canIndex, CanStatus& status) = 0;
    virtual UINT getReceiveCount(DWORD canIndex) = 0;
    virtual bool clearBuffer(DWORD canIndex) = 0;
    virtual UINT transmit(DWORD canIndex, const CanObject* frames,
                          UINT count) = 0;
    virtual UINT receive(DWORD canIndex, CanObject* frames,
                         UINT count, int waitTime) = 0;

    // 便利方法
    bool transmitSingle(DWORD canIndex, const CanObject& frame) {
        return transmit(canIndex, &frame, 1) == 1;
    }

    bool receiveSingle(DWORD canIndex, CanObject& frame,
                       int waitTime = -1) {
        return receive(canIndex, &frame, 1, waitTime) == 1;
    }
};

// C接口兼容层（保持与原有C代码兼容）
#ifdef __cplusplus
extern "C" {
#endif

// 兼容类型定义
typedef BoardInfo VCI_BOARD_INFO;
typedef CanObject VCI_CAN_OBJ;
typedef CanStatus VCI_CAN_STATUS;
typedef ErrorInfo VCI_ERR_INFO;
typedef InitConfig VCI_INIT_CONFIG;

typedef BoardInfo* PVCI_BOARD_INFO;
typedef CanObject* PVCI_CAN_OBJ;
typedef CanStatus* PVCI_CAN_STATUS;
typedef ErrorInfo* PVCI_ERR_INFO;
typedef InitConfig* PVCI_INIT_CONFIG;

// 兼容函数声明
DWORD VCI_OpenDevice(DWORD DeviceType, DWORD DeviceInd,
                     DWORD Reserved);
DWORD VCI_CloseDevice(DWORD DeviceType, DWORD DeviceInd);
DWORD VCI_InitCAN(DWORD DeviceType, DWORD DeviceInd, DWORD CANInd,
                  PVCI_INIT_CONFIG pInitConfig);
DWORD VCI_ReadBoardInfo(DWORD DeviceType, DWORD DeviceInd,
                        PVCI_BOARD_INFO pInfo);
DWORD VCI_ReadErrInfo(DWORD DeviceType, DWORD DeviceInd, DWORD CANInd,
                      PVCI_ERR_INFO pErrInfo);
DWORD VCI_ReadCANStatus(DWORD DeviceType, DWORD DeviceInd,
                        DWORD CANInd, PVCI_CAN_STATUS pCANStatus);
DWORD VCI_GetReference(DWORD DeviceType, DWORD DeviceInd,
                       DWORD CANInd, DWORD RefType, PVOID pData);
DWORD VCI_SetReference(DWORD DeviceType, DWORD DeviceInd,
                       DWORD CANInd, DWORD RefType, PVOID pData);
ULONG VCI_GetReceiveNum(DWORD DeviceType, DWORD DeviceInd,
                        DWORD CANInd);
DWORD VCI_ClearBuffer(DWORD DeviceType, DWORD DeviceInd,
                      DWORD CANInd);
DWORD VCI_StartCAN(DWORD DeviceType, DWORD DeviceInd, DWORD CANInd);
DWORD VCI_ResetCAN(DWORD DeviceType, DWORD DeviceInd, DWORD CANInd);
ULONG VCI_Transmit(DWORD DeviceType, DWORD DeviceInd, DWORD CANInd,
                   PVCI_CAN_OBJ pSend, UINT Len);
ULONG VCI_Receive(DWORD DeviceType, DWORD DeviceInd, DWORD CANInd,
                  PVCI_CAN_OBJ pReceive, UINT Len, INT WaitTime);

#ifdef __cplusplus
}
#endif

#endif  // CONTROLCAN_H
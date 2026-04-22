#ifndef REMOTE_TASK_H
#define REMOTE_TASK_H

#include "main.h"
#include "usart.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* ========================= 协议与超时参数 ========================= */

#define REMOTE_RX_LEN 25U

/* ========================= 原始数据范围定义 ========================= */

constexpr int16_t REMOTE_DATA_RAW_MIN = 321;
constexpr int16_t REMOTE_DATA_RAW_MAX = 1663;
constexpr int16_t REMOTE_DATA_RAW_MID = (REMOTE_DATA_RAW_MIN + REMOTE_DATA_RAW_MAX) / 2;
constexpr float REMOTE_JOYSTICK_DATA_RANGE = 100.0f;

/* ========================= 数据结构定义 ========================= */

/**
 * @brief 摇杆数据
 */
typedef struct
{
    float X;
    float Y;
} Joystick_t;

/**
 * @brief 二态开关状态
 */
typedef enum
{
    BINARY_SWITCH_UNKNOWN = 0,
    BINARY_SWITCH_LOW = 1,
    BINARY_SWITCH_HIGH = 2
} BinarySwitch_e;

/**
 * @brief 三态开关状态
 */
typedef enum
{
    TRIPLE_SWITCH_UNKNOWN = 0,
    TRIPLE_SWITCH_LOW = 1,
    TRIPLE_SWITCH_MID = 2,
    TRIPLE_SWITCH_HIGH = 3
} TripleSwitch_e;

/**
 * @brief 遥控器标准化后的数据
 */
typedef struct
{
    Joystick_t Joystick_Left;
    Joystick_t Joystick_Right;

    TripleSwitch_e Switch_A;
    TripleSwitch_e Switch_B;
    TripleSwitch_e Switch_C;
    TripleSwitch_e Switch_D;
    TripleSwitch_e Switch_E;
    BinarySwitch_e Switch_F;
    TripleSwitch_e Switch_G;
    BinarySwitch_e Switch_H;

    float Reserved_1;
    float Reserved_2;
    float Reserved_3;
    float Reserved_4;
} RemoteData_t;

/**
 * @brief 双板通信时用的压缩传输结构
 * @note 只打包常用摇杆和开关
 */
#pragma pack(push, 1)
typedef struct
{
    int16_t lx;
    int16_t ly;
    int16_t rx;
    int16_t ry;
    uint16_t switches;
    uint16_t details;
} RemoteTransfer_t;
#pragma pack(pop)

/* ========================= Remote 组件 ========================= */

/**
 * @brief 遥控器接收与解析组件
 *
 * @details
 * 该组件负责：
 * - UART 中断接收一帧 SBUS 数据
 * - 解析 CH0~CH15
 * - 转换为摇杆 / 开关 / 预留通道
 * - 提供在线状态与上层读取接口
 *
 * 推荐用法：
 * 1. Init(&REMOTE_UART)
 * 2. StartReceive()
 * 3. 在 HAL_UART_RxCpltCallback 里转调 UartRxCpltCallback()
 * 4. 在你自己的 RTOS 任务里周期调用 Service(HAL_GetTick())
 */
class Remote
{
public:
    Remote();

    /**
     * @brief 初始化 Remote 组件
     * @param uart 绑定的 UART 句柄
     */
    void Init(UART_HandleTypeDef* uart);

    /**
     * @brief 启动一次串口接收
     */
    void StartReceive();

    /**
     * @brief 重置状态并重新启动串口接收
     */
    void Reset();

    /**
     * @brief UART 接收完成回调
     * @note 应在 HAL_UART_RxCpltCallback 中转调
     */
    void UartRxCpltCallback();

    /**
     * @brief 遥控器服务函数
     * @param now_ms 当前系统时间戳，一般传 HAL_GetTick()
     *
     * @details
     * 推荐在你自己的 RTOS 任务循环中调用：
     * @code
     * for (;;)
     * {
     *     Remote::remote.Service(HAL_GetTick());
     *     osDelay(1);
     * }
     * @endcode
     */
    void Service(uint32_t now_ms);

    /**
     * @brief 老框架兼容接口
     */
    void Handle();

    /**
     * @brief 当前是否在线
     */
    bool Online() const;

    /**
     * @brief 数据当前是否可用
     */
    bool DataAvailable() const;

    /**
     * @brief 获取当前解析后的数据
     */
    bool Data_Available() const
    {
        return DataAvailable();
    }

    /**
     * @brief 获取处理后的遥控器数据
     * @return 数据指针，不做空判断
     */
    const RemoteData_t* GetData() const;

    /**
     * @brief 使能或关闭位置环
     */
    const RemoteData_t* Get_Data() const
    {
        return GetData();
    }

    /**
     * @brief 打包为双板通信格式
     * @param buf 输出缓冲区，至少 12 字节
     */
    void PackTransferData(uint8_t* buf);

    /**
     * @brief 从双板通信格式还原遥控器数据
     * @param buf 输入缓冲区，至少 12 字节
     */
    void UnpackTransferData(uint8_t* buf);

private:
    void RestartReceive();
    bool ProcessFrame(const uint8_t* buf);
    void ProcessRemoteData();

    float ParseJoystickValue(int16_t raw_data);
    BinarySwitch_e ParseBinarySwitchValue(int16_t raw_data);
    TripleSwitch_e ParseTripleSwitchValue(int16_t raw_data);

private:
    UART_HandleTypeDef* uart_handle;

    uint8_t rc_data[REMOTE_RX_LEN];
    uint8_t rc_data_copy[REMOTE_RX_LEN];

    volatile bool rx_available;
    uint32_t last_rx_tick;
    uint32_t last_reset_tick;
    bool online_flag;

    int16_t channels[16];
    bool frame_lost;
    bool fail_safe;
    bool data_available_flag;

public:
    RemoteData_t data;

    static Remote remote;
};

#endif  // REMOTE_TASK_H

#ifndef UART_RECEIVER_H
#define UART_RECEIVER_H

#include "UartManager.h"

/**
 * @brief UART接收通用逻辑
 */
class UartReceiver
{
public:
    uint32_t uart_id = 0;              // UART端口编号
    size_t receive_length = 0;         // 接收长度
    bool use_idle_receive = false;     // 是否使用空闲中断接收
    uint32_t watchdog_timeout = 1000;  // 看门狗超时时间 (ms)

private:
    bool initialized = false;        // 是否已初始化
    UartRxDevice rx_device;          // UART Rx设备对象
    uint8_t* dma_buffer = nullptr;   // DMA缓冲区指针
    uint8_t* data_buffer = nullptr;  // 数据缓冲区指针
    size_t data_length = 0;          // 接收到的数据长度 (0表示当前无可用数据)

    uint32_t receive_start_time = 0;  // 开始接收时间
    bool online_flag = false;         // 在线标志

    uint32_t error_count = 0;          // 累计错误次数
    uint32_t last_error_code = 0;      // 最近一次错误码 (HAL_UART_ERROR_xxx)
    uint32_t last_error_log_time = 0;  // 上次错误日志输出时间

public:
    UartReceiver()
    {
    }

    UartReceiver(const UartReceiver&) = delete;
    UartReceiver(UartReceiver&&) = delete;

    /**
     * @brief 初始化UART接收
     */
    void Init();

    /**
     * @brief 初始化UART接收
     * @param uart_id UART端口编号
     * @param receive_length 接收长度
     * @param use_idle_receive 是否使用空闲中断接收
     * @param watchdog_timeout 看门狗超时时间 (tick)
     */
    void Init(uint32_t uart_id, size_t receive_length, bool use_idle_receive = false, uint32_t watchdog_timeout = 1000);

    /**
     * @brief 处理UART接收
     * @details 应在任务中定时调用
     */
    void Handle();

    /**
     * @brief 重置UART接收
     */
    void Reset();

    /**
     * @brief 获取接收到的数据长度
     * @return 接收到的数据
     */
    size_t Available() const;

    /**
     * @brief 获取接收到的数据
     * @return 缓冲区指针
     */
    const uint8_t* Data() const;

    /**
     * @brief 将数据标记为已接收
     */
    void ConsumeData();

    /**
     * @brief 判断设备是否在线
     * @return 是否在线
     */
    bool Online() const
    {
        return online_flag;
    }

private:
    void Process_RxCplt(size_t rx_length);

    void StartReceive();

    void RxCpltCallback();
    void RxEventCallback(uint16_t size);
    void RxErrorCallback(uint32_t error_code);

    static void RxCpltCallback_Wrapper(void* context);
    static void RxEventCallback_Wrapper(void* context, uint16_t size);
    static void RxErrorCallback_Wrapper(void* context, uint32_t error_code);
};

#endif  // UART_RECEIVER_H

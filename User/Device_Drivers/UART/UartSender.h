#ifndef UART_SENDER_H
#define UART_SENDER_H

#include "UartManager.h"

/**
 * @brief UART发送通用逻辑
 */
class UartSender
{
public:
    uint32_t uart_id = 0;        // UART端口编号
    size_t max_send_length = 0;  // 发送长度上限
    uint32_t send_duration = 0;  // 发送间隔 (ms, 保证两次发送间隔不小于该值)

private:
    bool initialized = false;
    UartTxDevice tx_device{};        // UART Tx设备
    uint8_t* dma_buffer = nullptr;   // DMA缓冲区
    uint8_t* data_buffer = nullptr;  // 数据缓冲区
    size_t data_length = 0;          // 当前数据长度
    uint32_t last_send_tick = 0;     // 上次发送时间

    uint32_t error_count = 0;          // 累计错误次数
    uint32_t last_error_code = 0;      // 最近一次错误码 (HAL_UART_ERROR_xxx)
    uint32_t last_error_log_time = 0;  // 上次错误日志输出时间

public:
    UartSender()
    {
    }

    UartSender(const UartSender&) = delete;
    UartSender(UartSender&&) = delete;

    /**
     * @brief 初始化UART发送
     */
    void Init();

    /**
     * @brief 初始化UART发送
     * @param uart_id UART端口编号
     * @param max_send_length 发送长度上限
     * @param send_duration 发送间隔 (ms, 保证两次发送间隔不小于该值)
     */
    void Init(uint32_t uart_id, size_t max_send_length, uint32_t send_duration);

    /**
     * @brief 写入待发送的数据
     * @param data 数据指针
     * @param data_length 数据长度
     */
    void WriteData(const uint8_t* data, size_t data_length);

    /**
     * @brief 判断是否有待发送的数据
     * @return 是否有待发送的数据
     */
    bool HasData() const;

    /**
     * @brief 主循环逻辑
     */
    void Handle();

private:
    void TxCpltCallback();
    void TxErrorCallback(uint32_t error_code);

    void StartTransmit();

private:
    static void TxCpltCallback_Wrapper(void* context);
    static void TxErrorCallback_Wrapper(void* context, uint32_t error_code);
};

#endif  // UART_SENDER_H

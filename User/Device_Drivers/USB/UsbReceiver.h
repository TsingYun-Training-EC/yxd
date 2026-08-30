#ifndef USB_RECEIVER_H
#define USB_RECEIVER_H

#include "USBManager.h"

/**
 * @brief USB CDC接收通用逻辑
 */
class UsbReceiver
{
public:
    size_t receive_length = 0;         // 接收长度上限
    uint32_t watchdog_timeout = 1000;  // 看门狗超时时间(ms)

private:
    bool initialized = false;       // 是否已初始化
    UsbRxDevice rx_device{};        // USB Rx设备对象
    uint8_t* data_buffer = nullptr; // 数据缓冲区指针
    size_t data_length = 0;         // 接收到的数据长度

    uint32_t last_rx_tick = 0; // 最近一次接收时间
    bool online_flag = false; // 在线标志

public:
    UsbReceiver()
    {
    }

    UsbReceiver(const UsbReceiver&) = delete;
    UsbReceiver(UsbReceiver&&) = delete;

    /**
     * @brief 初始化USB接收
     */
    void Init();

    /**
     * @brief 初始化USB接收
     * @param receive_length 接收长度上限
     * @param watchdog_timeout 看门狗超时时间(ms)
     */
    void Init(size_t receive_length, uint32_t watchdog_timeout = 1000);

    /**
     * @brief 处理USB接收
     * @details 应在任务中定时调用，用于在线状态维护。
     */
    void Handle();

    /**
     * @brief 重置USB接收状态
     */
    void Reset();

    /**
     * @brief 获取接收到的数据长度
     * @return 接收到的数据长度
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
    void RxCallback(const uint8_t* data, uint16_t size);

    static void RxCallback_Wrapper(void* context, const uint8_t* data, uint16_t size);
};

#endif  // USB_RECEIVER_H

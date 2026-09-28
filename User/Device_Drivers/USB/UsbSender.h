#ifndef USB_SENDER_H
#define USB_SENDER_H

#include "USBManager.h"

/**
 * @brief USB CDC发送通用逻辑
 */
class UsbSender
{
public:
    size_t max_send_length = 0;   // 发送长度上限
    uint32_t send_duration = 0;   // 发送间隔(ms)

private:
    bool initialized = false;
    UsbTxDevice tx_device{};       // USB Tx设备
    uint8_t* tx_buffer = nullptr;  // 正在发送的缓冲区
    uint8_t* data_buffer = nullptr; // 待发送数据缓冲区
    size_t data_length = 0;        // 当前待发送数据长度
    uint32_t last_send_tick = 0;   // 上次发送时间

public:
    UsbSender()
    {
    }

    UsbSender(const UsbSender&) = delete;
    UsbSender(UsbSender&&) = delete;

    /**
     * @brief 初始化USB发送
     */
    void Init();

    /**
     * @brief 初始化USB发送
     * @param max_send_length 发送长度上限
     * @param send_duration 发送间隔(ms)
     */
    void Init(size_t max_send_length, uint32_t send_duration);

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

    bool StartTransmit();

private:
    static void TxCpltCallback_Wrapper(void* context);
};

#endif  // USB_SENDER_H

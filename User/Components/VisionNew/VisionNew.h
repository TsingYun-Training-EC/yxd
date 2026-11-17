#ifndef VISION_NEW_H
#define VISION_NEW_H

#include "VisionNew_Data.h"
#include "UsbReceiver.h"
#include "UsbSender.h"
#include "Buffer.h"
#include "Messaging.h"
#include "Task_Para.h"
#include "elog.h"

template<typename TData>
struct VisionNew_Rx
{
    uint8_t cmd_id = 0;
    uint32_t timeout = 1000;

    Output<TData> out{};

    uint32_t last_received_time = UINT32_MAX;

    bool Online() const
    {
        return last_received_time != UINT32_MAX && HAL_GetTick() - last_received_time <= timeout;
    }
};

template<typename TData>
struct VisionNew_Tx
{
    uint8_t cmd_id = 0;
    uint32_t send_duration = 0;

    Input<TData> in{};

    uint32_t last_send_time = 0;
};

constexpr size_t VISION_NEW_RX_LENGTH = 32;
constexpr size_t VISION_NEW_RX_BUF_SIZE = 512;

constexpr size_t VISION_NEW_TX_LENGTH = 64;
constexpr size_t VISION_NEW_TX_BUF_SIZE = 512;

/**
 * @brief 新视觉通信协议 (一链路多帧)
 */
class VisionNew
{
public:
    VisionNew_Rx<Autoaim_Command> autoaim_cmd{.cmd_id = 3, .timeout = 100};

    VisionNew_Tx<Autoaim_Feedback> autoaim_feedback{.cmd_id = 0, .send_duration = 2};
    VisionNew_Tx<Decision_Feedback> decision_feedback{.cmd_id = 1, .send_duration = 100};

private:
    UsbReceiver receiver{};
    Buffer rx_buffer{};

    UsbSender sender{};
    Buffer tx_buffer{};

public:
    void Init();

    void Service(uint32_t now_ms);

    bool HealthCheck();

    static TaskPara GetTaskPara()
    {
        return {
            .period_ms = 1,
            .stack_words = 1024,
            .priority = kPriorityControl
        };
    }

private:
    void Rx_ProcessBuffer();
    int Rx_ProcessFrame(const uint8_t* frame, size_t max_size);
    void Rx_Dispatch(uint8_t cmd_id, const uint8_t* data, size_t data_length);
    template<typename TData>
    static void Rx_DispatchTo(VisionNew_Rx<TData>& rx_struct, uint8_t cmd_id, const uint8_t* data, size_t data_length);

    bool Tx_SendFrame(uint8_t cmd_id, const uint8_t* data, size_t data_length);
    void Tx_Collect();
    template<typename TData>
    void Tx_CollectFrom(VisionNew_Tx<TData>& tx_struct);
};

template<typename TData>
void VisionNew::Rx_DispatchTo(VisionNew_Rx<TData>& rx_struct, uint8_t cmd_id, const uint8_t* data, size_t data_length)
{
    bool cmd_ok = cmd_id == rx_struct.cmd_id, length_ok = data_length == sizeof(TData);
    if (cmd_ok && length_ok)
    {
        rx_struct.last_received_time = HAL_GetTick();
        rx_struct.out.setExpiry(rx_struct.timeout);
        rx_struct.out.write(*(TData*)data);
    }

    if (cmd_ok && !length_ok)
    {
        elog_warn("VisionNew", "Received cmd_id=%d with wrong length, received=%d, expected=%d", (int)cmd_id, (int)data_length, (int)sizeof(TData));
    }
}

template<typename TData>
void VisionNew::Tx_CollectFrom(VisionNew_Tx<TData>& tx_struct)
{
    tx_struct.in.refresh();

    if (HAL_GetTick() - tx_struct.last_send_time >= tx_struct.send_duration && tx_struct.in.available())
    {
        bool success = Tx_SendFrame(tx_struct.cmd_id, (uint8_t*)&*tx_struct.in, sizeof(TData));
        if (success)
            tx_struct.last_send_time = HAL_GetTick();
    }
}

#endif  // VISION_NEW_H

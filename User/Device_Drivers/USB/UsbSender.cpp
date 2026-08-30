#include "UsbSender.h"

#include "stm32h7xx_hal.h"

#include <cassert>
#include <cstdlib>
#include <cstring>

#include "IRQ.h"

void UsbSender::Init()
{
    assert(!initialized);

    assert(max_send_length > 0);

    data_buffer = (uint8_t*)std::malloc(max_send_length);
    assert(data_buffer != nullptr);

    tx_buffer = (uint8_t*)std::malloc(max_send_length);
    assert(tx_buffer != nullptr);

    tx_device = {
        .context = this,
        .tx_cplt_callback = TxCpltCallback_Wrapper
    };
    USBManager::manager.RegisterTx(&tx_device);

    initialized = true;
}

void UsbSender::Init(size_t max_send_length, uint32_t send_duration)
{
    this->max_send_length = max_send_length;
    this->send_duration = send_duration;

    Init();
}

void UsbSender::WriteData(const uint8_t* data, size_t data_length)
{
    assert(initialized);
    assert(data != nullptr || data_length == 0);
    assert(data_length <= max_send_length);

    DISABLE_IRQ
    {
        this->data_length = data_length;
        if (data_length > 0)
        {
            std::memcpy(data_buffer, data, data_length);
        }
    }
}

bool UsbSender::HasData() const
{
    return data_length > 0;
}

void UsbSender::Handle()
{
    assert(initialized);

    if (data_length == 0)
        return;

    if (HAL_GetTick() - last_send_tick < send_duration)
        return;

    if (tx_device.IsTxBusy())
        return;

    StartTransmit();
}

void UsbSender::TxCpltCallback()
{
    if (!initialized)
        return;

    // USB CDC发送完成回调运行在USB中断上下文中，不在这里继续提交下一包。
}

bool UsbSender::StartTransmit()
{
    bool success = false;

    DISABLE_IRQ
    {
        if (data_length > 0)
        {
            std::memcpy(tx_buffer, data_buffer, data_length);
            success = tx_device.StartTransmit(tx_buffer, data_length);
            if (success)
            {
                data_length = 0;
                last_send_tick = HAL_GetTick();
            }
        }
    }

    return success;
}

void UsbSender::TxCpltCallback_Wrapper(void* context)
{
    auto* self = (UsbSender*)context;
    self->TxCpltCallback();
}

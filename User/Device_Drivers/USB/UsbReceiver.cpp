#include "UsbReceiver.h"

#include "stm32h7xx_hal.h"

#include <cassert>
#include <cstdlib>
#include <cstring>

#include "IRQ.h"

void UsbReceiver::Init()
{
    assert(!initialized);

    assert(receive_length > 0);
    assert(watchdog_timeout > 0);

    data_buffer = (uint8_t*)std::malloc(receive_length);
    assert(data_buffer != nullptr);

    rx_device = {
        .context = this,
        .rx_callback = RxCallback_Wrapper
    };
    USBManager::manager.RegisterRx(&rx_device);

    initialized = true;
    online_flag = false;
    last_rx_tick = HAL_GetTick();
}

void UsbReceiver::Init(size_t receive_length, uint32_t watchdog_timeout)
{
    this->receive_length = receive_length;
    this->watchdog_timeout = watchdog_timeout;

    Init();
}

void UsbReceiver::Handle()
{
    assert(initialized);

    if (online_flag && HAL_GetTick() - last_rx_tick > watchdog_timeout)
    {
        Reset();
    }
}

void UsbReceiver::Reset()
{
    assert(initialized);

    DISABLE_IRQ
    {
        data_length = 0;
        online_flag = false;
    }
}

size_t UsbReceiver::Available() const
{
    return data_length;
}

const uint8_t* UsbReceiver::Data() const
{
    assert(Available());

    return data_buffer;
}

void UsbReceiver::ConsumeData()
{
    DISABLE_IRQ
    {
        data_length = 0;
    }
}

void UsbReceiver::RxCallback(const uint8_t* data, uint16_t size)
{
    if (!initialized)
        return;

    size_t copy_length = size;
    if (copy_length > receive_length)
    {
        copy_length = receive_length;
    }

    DISABLE_IRQ
    {
        if (copy_length > 0)
        {
            std::memcpy(data_buffer, data, copy_length);
        }
        data_length = copy_length;
        last_rx_tick = HAL_GetTick();
        online_flag = true;
    }
}

void UsbReceiver::RxCallback_Wrapper(void* context, const uint8_t* data, uint16_t size)
{
    auto* self = (UsbReceiver*)context;
    self->RxCallback(data, size);
}

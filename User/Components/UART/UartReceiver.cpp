#include "UartReceiver.h"

#include "cmsis_os2.h"

#include <cassert>
#include <cstring>
#include <cstdlib>
#include "dma_memory.h"
#include "memory_sync.h"
#include "freertos.h"

void UartReceiver::Init()
{
    assert(state == UartRxState::None);
    assert(receive_length > 0);
    assert(watchdog_timeout > 0);

    data_buffer = (uint8_t*)std::malloc(receive_length);
    assert(data_buffer != nullptr);

    dma_buffer = Allocate_DMABuffer(receive_length);
    assert(dma_buffer != nullptr);

    rx_device = {
        .uart_id = uart_id,
        .context = this,
        .rx_cplt_callback = RxCpltCallback_Wrapper,
        .rx_event_callback = RxEventCallback_Wrapper,
        .rx_abort_callback = RxAbortCallback_Wrapper
    };
    UartManager::manager.RegisterRx(&rx_device);

    state = UartRxState::Idle;
}

void UartReceiver::Init(uint32_t uart_id, size_t receive_length, bool use_idle_receive, uint32_t watchdog_timeout)
{
    this->uart_id = uart_id;
    this->receive_length = receive_length;
    this->use_idle_receive = use_idle_receive;
    this->watchdog_timeout = watchdog_timeout;

    Init();
}

void UartReceiver::Handle()
{
    if (state == UartRxState::None)
        return;

    if (state == UartRxState::Receiving)
        receive_start_time++;

    State_FSM();
}

size_t UartReceiver::Available() const
{
    return data_length;
}

const uint8_t* UartReceiver::Data() const
{
    assert(Available());

    return data_buffer;
}

void UartReceiver::ConsumeData()
{
    data_length = 0;
}

void UartReceiver::State_FSM()
{
    assert(state != UartRxState::None);

    switch (state)
    {
        case UartRxState::Idle:
            {
                bool success;
                if (use_idle_receive)
                    success = rx_device.StartIdleReceive(dma_buffer, receive_length);
                else
                    success = rx_device.StartReceive(dma_buffer, receive_length);

                if (success)
                {
                    state = UartRxState::Receiving;
                    receive_start_time = osKernelGetTickCount();
                }
            }
            break;

        case UartRxState::Receiving:
            if (osKernelGetTickCount() - receive_start_time > watchdog_timeout)
            {
                rx_device.AbortReceive_IT();
                state = UartRxState::Aborting;
            }
            break;

        case UartRxState::Aborting:
            break;

        default:
            break;
    }
}

void UartReceiver::Process_RxCplt(size_t rx_length)
{
    data_length = rx_length;
    MEMORY_SYNC(dma_buffer, receive_length)
    {
        std::memcpy(data_buffer, dma_buffer, rx_length);
    }

    last_received_time = osKernelGetTickCount();
    state = UartRxState::Idle;
    State_FSM();
}

void UartReceiver::RxCpltCallback()
{
    Process_RxCplt(receive_length);
}

void UartReceiver::RxEventCallback(uint16_t size)
{
    Process_RxCplt(size);
}

void UartReceiver::RxAbortCallback()
{
    state = UartRxState::Idle;
    State_FSM();
}

void UartReceiver::RxCpltCallback_Wrapper(void* context)
{
    auto* self = (UartReceiver*)context;
    self->RxCpltCallback();
}

void UartReceiver::RxEventCallback_Wrapper(void* context, uint16_t size)
{
    auto* self = (UartReceiver*)context;
    self->RxEventCallback(size);
}

void UartReceiver::RxAbortCallback_Wrapper(void* context)
{
    auto* self = (UartReceiver*)context;
    self->RxAbortCallback();
}

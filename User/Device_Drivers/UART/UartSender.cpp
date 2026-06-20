#include "UartSender.h"

#include <cstdlib>
#include <cassert>
#include <cstring>
#include "dma_memory.h"
#include "IRQ.h"

void UartSender::Init()
{
    assert(!initialized);

    assert(max_send_length > 0);

    // 分配数据缓冲区
    data_buffer = (uint8_t*)std::malloc(max_send_length);
    assert(data_buffer != nullptr);

    // 分配DMA缓冲区
    dma_buffer = Allocate_DMABuffer(max_send_length);
    assert(dma_buffer != nullptr);

    // 初始化Tx设备
    tx_device = {
        .uart_id = uart_id,
        .context = this,
        .tx_cplt_callback = TxCpltCallback_Wrapper
    };
    UartManager::manager.RegisterTx(&tx_device);

    initialized = true;
}

void UartSender::Init(uint32_t uart_id, size_t max_send_length, uint32_t send_duration)
{
    this->uart_id = uart_id;
    this->max_send_length = max_send_length;
    this->send_duration = send_duration;

    Init();
}

void UartSender::WriteData(const uint8_t* data, size_t data_length)
{
    assert(initialized);

    assert(data_length <= max_send_length);

    TASK_CRITICAL
    {
        this->data_length = data_length;
        if (data_length > 0)
            std::memcpy(data_buffer, data, data_length);
    }
}

bool UartSender::HasData() const
{
    return data_length > 0;
}

void UartSender::Handle()
{
    assert(initialized);

    if (!tx_device.IsTxBusy() && data_length > 0 && HAL_GetTick() - last_send_tick >= send_duration)
        StartTransmit();
}

void UartSender::TxCpltCallback()
{
    if (!initialized)
        return;

    if (data_length > 0 && HAL_GetTick() - last_send_tick >= send_duration)
        StartTransmit();
}

void UartSender::StartTransmit()
{
    TASK_CRITICAL
    {
        std::memcpy(dma_buffer, data_buffer, data_length);
        tx_device.StartTransmit(dma_buffer, data_length);

        data_length = 0;
    }

    last_send_tick = HAL_GetTick();
}

void UartSender::TxCpltCallback_Wrapper(void* context)
{
    auto* self = (UartSender*)context;
    self->TxCpltCallback();
}

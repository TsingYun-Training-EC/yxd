#include "UartReceiver.h"

#include "cmsis_os2.h"
#include "elog.h"

#include <cassert>
#include <cstring>
#include <cstdlib>
#include "dma_memory.h"
#include "IRQ.h"
#include "UART_Config.h"

constexpr uint32_t ERROR_LOG_INTERVAL = 1000;

void UartReceiver::Init()
{
    assert(!initialized);

    assert(receive_length > 0);
    assert(watchdog_timeout > 0);

    // 分配数据缓冲区
    data_buffer = (uint8_t*)std::malloc(receive_length);
    assert(data_buffer != nullptr);

    // 分配DMA缓冲区
    dma_buffer = Allocate_DMABuffer(receive_length);
    assert(dma_buffer != nullptr);

    // 注册设备
    rx_device = {
        .uart_id = uart_id,
        .context = this,
        .rx_cplt_callback = RxCpltCallback_Wrapper,
        .rx_event_callback = RxEventCallback_Wrapper,
        .rx_abort_callback = nullptr,
        .rx_error_callback = RxErrorCallback_Wrapper
    };
    UartManager::manager.RegisterRx(&rx_device);

    initialized = true;
    online_flag = false;

    // 开启接收
    StartReceive();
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
    assert(initialized);

    // 看门狗: 本轮接收超时，则重启接收
    if (osKernelGetTickCount() - receive_start_time > watchdog_timeout)
    {
        Reset();
    }
}

void UartReceiver::Reset()
{
    assert(initialized);

    online_flag = false;

    TASK_CRITICAL
    {
        rx_device.AbortReceive();
        StartReceive();
    }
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

void UartReceiver::Process_RxCplt(size_t rx_length)
{
    online_flag = true;
    data_length = rx_length;
    std::memcpy(data_buffer, dma_buffer, rx_length);

    TASK_CRITICAL
    {
        StartReceive();
    }
}

void UartReceiver::StartReceive()
{
    assert(initialized);

    bool success;
    if (use_idle_receive)
    {
        success = rx_device.StartIdleReceive(dma_buffer, receive_length);
    }
    else
    {
        success = rx_device.StartReceive(dma_buffer, receive_length);
    }

    if (success)
    {
        receive_start_time = osKernelGetTickCount();
    }
    else
    {
        uint32_t now = osKernelGetTickCount();
        if (now - last_error_log_time >= ERROR_LOG_INTERVAL)
        {
            last_error_log_time = now;
#ifdef UART_LOG_ERRORS
            elog_warn("UART", "UART%d Rx restart failed", (int)uart_id);
#endif
        }
    }
}

void UartReceiver::RxCpltCallback()
{
    if (!initialized)
        return;

    Process_RxCplt(receive_length);
}

void UartReceiver::RxEventCallback(uint16_t size)
{
    if (!initialized)
        return;

    Process_RxCplt(size);
}

void UartReceiver::RxErrorCallback(uint32_t error_code)
{
    if (!initialized)
        return;

    error_count++;
    last_error_code = error_code;

    // 错误会终止Rx传输，需在中断上下文立即重启接收
    if (!rx_device.IsRxBusy())
    {
        TASK_CRITICAL
        {
            StartReceive();
        }
    }

    uint32_t now = osKernelGetTickCount();
    if (now - last_error_log_time >= ERROR_LOG_INTERVAL)
    {
        last_error_log_time = now;
#ifdef UART_LOG_ERRORS
        elog_warn("UART", "UART%d rx error: code=0x%X count=%u", (int)uart_id, (unsigned)error_code, (unsigned)error_count);
#endif
    }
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

void UartReceiver::RxErrorCallback_Wrapper(void* context, uint32_t error_code)
{
    auto* self = (UartReceiver*)context;
    self->RxErrorCallback(error_code);
}

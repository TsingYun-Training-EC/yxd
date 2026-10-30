#include "UartManager.h"

#include <cassert>
#include "IRQ.h"
#include "usart.h"

bool UartRxDevice::StartReceive(uint8_t* buffer, size_t length)
{
    assert(huart != nullptr);

    if (IsRxBusy())
        return false;

    auto status = HAL_UART_Receive_DMA(huart, buffer, length);
    return status == HAL_OK;
}

bool UartRxDevice::StartIdleReceive(uint8_t* buffer, size_t max_length)
{
    assert(huart != nullptr);

    if (IsRxBusy())
        return false;

    auto status = HAL_UARTEx_ReceiveToIdle_DMA(huart, buffer, max_length);
    return status == HAL_OK;
}

bool UartRxDevice::AbortReceive()
{
    assert(huart != nullptr);

    auto status = HAL_UART_AbortReceive(huart);
    return status == HAL_OK;
}

bool UartRxDevice::IsRxBusy()
{
    assert(huart != nullptr);

    // return HAL_UART_GetState(huart) & HAL_UART_STATE_BUSY_RX;
    return huart->RxState != HAL_UART_STATE_READY;
}

bool UartTxDevice::StartTransmit(const uint8_t* buffer, size_t length)
{
    assert(huart != nullptr);

    if (IsTxBusy())
        return false;

    if (length == 0)
        return false;

    auto status = HAL_UART_Transmit_DMA(huart, buffer, length);
    return status == HAL_OK;
}

bool UartTxDevice::IsTxBusy()
{
    assert(huart != nullptr);

    return huart->gState != HAL_UART_STATE_READY;
}

void UartManager::RegisterRx(UartRxDevice* rx_device)
{
    auto* huart = GetHandleByID(rx_device->uart_id);
    assert(huart != nullptr);

    auto* route = GetRoute(huart, true);
    assert(route != nullptr);
    assert(route->rx_device == nullptr);

    route->rx_device = rx_device;
    rx_device->huart = huart;
}

void UartManager::RegisterTx(UartTxDevice* tx_device)
{
    auto* huart = GetHandleByID(tx_device->uart_id);
    assert(huart != nullptr);

    auto* route = GetRoute(huart, true);
    assert(route != nullptr);
    assert(route->tx_device == nullptr);

    route->tx_device = tx_device;
    tx_device->huart = huart;
}

void UartManager::UartRxCpltCallback(UART_HandleTypeDef* huart)
{
    auto* route = GetRoute(huart, false);
    if (route != nullptr && route->rx_device != nullptr)
    {
        auto* rx_device = route->rx_device;
        if (rx_device->rx_cplt_callback != nullptr)
        {
            (*rx_device->rx_cplt_callback)(rx_device->context);
        }
    }
}

void UartManager::UartRxEventCallback(UART_HandleTypeDef* huart, uint16_t size)
{
    auto* route = GetRoute(huart, false);
    if (route != nullptr && route->rx_device != nullptr)
    {
        auto* rx_device = route->rx_device;
        if (rx_device->rx_event_callback != nullptr)
        {
            (*rx_device->rx_event_callback)(rx_device->context, size);
        }
    }
}

void UartManager::UartRxAbortCallback(UART_HandleTypeDef* huart)
{
    auto* route = GetRoute(huart, false);
    if (route != nullptr && route->rx_device != nullptr)
    {
        auto* rx_device = route->rx_device;
        if (rx_device->rx_abort_callback != nullptr)
        {
            (*rx_device->rx_abort_callback)(rx_device->context);
        }
    }
}

void UartManager::UartTxCpltCallback(UART_HandleTypeDef* huart)
{
    auto* route = GetRoute(huart, false);
    if (route != nullptr && route->tx_device != nullptr)
    {
        auto* tx_device = route->tx_device;
        if (tx_device->tx_cplt_callback != nullptr)
        {
            (*tx_device->tx_cplt_callback)(tx_device->context);
        }
    }
}

void UartManager::UartErrorCallback(UART_HandleTypeDef* huart, uint32_t error_code)
{
    auto* route = GetRoute(huart, false);
    if (route == nullptr)
        return;

    if (route->rx_device != nullptr && route->rx_device->rx_error_callback != nullptr)
    {
        (*route->rx_device->rx_error_callback)(route->rx_device->context, error_code);
    }

    if (route->tx_device != nullptr && route->tx_device->tx_error_callback != nullptr)
    {
        (*route->tx_device->tx_error_callback)(route->tx_device->context, error_code);
    }
}

UartRoute* UartManager::GetRoute(UART_HandleTypeDef* huart, bool create_if_nonexist)
{
    assert(huart != nullptr);

    for (size_t i = 0; i < route_n; i++)
    {
        if (routes[i].huart == huart)
        {
            return &routes[i];
        }
    }

    if (create_if_nonexist)
    {
        assert(route_n < UART_MAX_COUNT);

        auto& route = routes[route_n++];
        route.huart = huart;

        return &route;
    }
    else
    {
        return nullptr;
    }
}

UART_HandleTypeDef* UartManager::GetHandleByID(uint32_t id)
{
    static UART_HandleTypeDef* UART_HANDLES[] = {nullptr, &huart1, &huart2, &huart3, nullptr, &huart5, nullptr, &huart7, &huart8, &huart9, &huart10};
    constexpr size_t UART_HANDLE_COUNT = sizeof(UART_HANDLES) / sizeof(UART_HANDLES[0]);

    if (id >= UART_HANDLE_COUNT)
    {
        return nullptr;
    }

    return UART_HANDLES[id];
}

UartManager UartManager::manager{};

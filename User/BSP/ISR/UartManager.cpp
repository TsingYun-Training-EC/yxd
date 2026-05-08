#include "UartManager.h"

#include <cassert>
#include "IRQ.h"

void UartManager::RegisterRx(UART_HandleTypeDef* huart, void* context, RxCpltCallback* rx_cplt_callback, RxEventCallback* rx_event_callback, RxAbortCallback* rx_abort_callback)
{
    DISABLE_IRQ
    {
        auto &route = *GetRoute(huart, true);

        assert(!route.rx_registered);

        route.rx_registered = true;
        route.rx_context = context;
        route.rx_cplt_callback = rx_cplt_callback;
        route.rx_event_callback = rx_event_callback;
        route.rx_abort_callback = rx_abort_callback;
    }
}

void UartManager::RegisterTx(UART_HandleTypeDef* huart, void* context, TxCpltCallback* tx_cplt_callback)
{
    DISABLE_IRQ
    {
        auto &route = *GetRoute(huart, true);

        assert(!route.tx_registered);

        route.tx_registered = true;
        route.tx_context = context;
        route.tx_cplt_callback = tx_cplt_callback;
    }
}

void UartManager::UartRxCpltCallback(UART_HandleTypeDef* huart)
{
    auto *route = GetRoute(huart, false);
    if (route == nullptr)
    {
        return;
    }

    if (route->rx_registered && route->rx_cplt_callback != nullptr)
    {
        route->rx_cplt_callback(route->rx_context);
    }
}

void UartManager::UartRxEventCallback(UART_HandleTypeDef* huart, uint16_t size)
{
    auto *route = GetRoute(huart, false);
    if (route == nullptr)
    {
        return;
    }

    if (route->rx_registered && route->rx_event_callback != nullptr)
    {
        route->rx_event_callback(route->rx_context, size);
    }
}

void UartManager::UartRxAbortCallback(UART_HandleTypeDef* huart)
{
    auto *route = GetRoute(huart, false);
    if (route == nullptr)
    {
        return;
    }

    if (route->rx_registered && route->rx_abort_callback != nullptr)
    {
        route->rx_abort_callback(route->rx_context);
    }
}

void UartManager::UartTxCpltCallback(UART_HandleTypeDef* huart)
{
    auto *route = GetRoute(huart, false);
    if (route == nullptr)
    {
        return;
    }

    if (route->tx_registered && route->tx_cplt_callback != nullptr)
    {
        route->tx_cplt_callback(route->tx_context);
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

        auto &route = routes[route_n++];
        route.huart = huart;

        return &route;
    }
    else
    {
        return nullptr;
    }
}

UartManager UartManager::manager{};

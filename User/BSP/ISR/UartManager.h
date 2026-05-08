#ifndef UART_MANAGER_H
#define UART_MANAGER_H

#include "stm32h7xx_hal.h"

constexpr size_t UART_MAX_COUNT = 10;

using RxCpltCallback = void(void* context);
using RxEventCallback = void(void* context, uint16_t size);
using RxAbortCallback = void(void* context);
using TxCpltCallback = void(void* context);

struct UartRoute
{
    UART_HandleTypeDef* huart = nullptr;

    bool rx_registered = false;
    void* rx_context = nullptr;
    RxCpltCallback* rx_cplt_callback = nullptr;
    RxEventCallback* rx_event_callback = nullptr;
    RxAbortCallback* rx_abort_callback = nullptr;

    bool tx_registered = false;
    void* tx_context = nullptr;
    TxCpltCallback* tx_cplt_callback = nullptr;
};

class UartManager
{
private:
    UartRoute routes[UART_MAX_COUNT]{};
    size_t route_n = 0;

public:
    void RegisterRx(UART_HandleTypeDef* huart, void* context, RxCpltCallback* rx_cplt_callback, RxEventCallback* rx_event_callback, RxAbortCallback* rx_abort_callback);

    void RegisterTx(UART_HandleTypeDef* huart, void* context, TxCpltCallback* tx_cplt_callback);

    void UartRxCpltCallback(UART_HandleTypeDef* huart);

    void UartRxEventCallback(UART_HandleTypeDef* huart, uint16_t size);

    void UartRxAbortCallback(UART_HandleTypeDef* huart);

    void UartTxCpltCallback(UART_HandleTypeDef* huart);

private:
    UartRoute* GetRoute(UART_HandleTypeDef* huart, bool create_if_nonexist);

public:
    static UartManager manager;
};

#endif  // UART_MANAGER_H

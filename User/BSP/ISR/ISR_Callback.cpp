#include "UartManager.h"
#include "stm32h7xx_hal.h"

void __attribute__((stack_protect)) HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart)
{
    UartManager::manager.UartRxCpltCallback(huart);
}

void __attribute__((stack_protect)) HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
    UartManager::manager.UartRxEventCallback(huart, Size);
}

void __attribute__((stack_protect)) HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef* huart)
{
    UartManager::manager.UartRxAbortCallback(huart);
}

void __attribute__((stack_protect)) HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart)
{
    UartManager::manager.UartTxCpltCallback(huart);
}

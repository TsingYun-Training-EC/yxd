#include "UartManager.h"
#include "stm32h7xx_hal.h"

void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart)
{
    UartManager::manager.UartRxCpltCallback(huart);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
    UartManager::manager.UartRxEventCallback(huart, Size);
}

void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef* huart)
{
    UartManager::manager.UartRxAbortCallback(huart);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart)
{
    UartManager::manager.UartTxCpltCallback(huart);
}

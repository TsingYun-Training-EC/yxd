#include "UartManager.h"
#include "stm32h7xx_hal.h"

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart)
{
    UartManager::manager.UartRxCpltCallback(huart);
}

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t Size)
{
    UartManager::manager.UartRxEventCallback(huart, Size);
}

extern "C" void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef* huart)
{
    UartManager::manager.UartRxAbortCallback(huart);
}

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef* huart)
{
    UartManager::manager.UartTxCpltCallback(huart);
}

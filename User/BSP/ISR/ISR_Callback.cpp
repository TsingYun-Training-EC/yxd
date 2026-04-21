#include "board_params.h"
#include "IMUTask.h"
#include "RemoteTask.h"


void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &IMU_UART)
    {
        IMU::imu.UartRxCpltCallback();
        return;
    }
    else if (huart == &REMOTE_UART)
    {
        Remote::remote.UartRxCpltCallback();
        return;
    }
}

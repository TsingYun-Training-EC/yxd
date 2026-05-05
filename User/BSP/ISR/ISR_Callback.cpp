#include "board_params.h"
#include "feature_config.h"
#include "IMUTask.h"
#include "JudgeTask.h"
#include "RemoteTask.h"

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart)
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
#ifdef ENABLE_JUDGE_NORMAL
    else if (huart == &JUDGE_UART)
    {
        Judge::judge.NormalUartRxCpltCallback();
        return;
    }
#endif
#ifdef ENABLE_JUDGE_TRANSMISSION
    else if (huart == &TRANSMISSION_UART)
    {
        Judge::judge.TransmissionUartRxCpltCallback();
        return;
    }
#endif
}

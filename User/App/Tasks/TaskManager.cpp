#include "TaskManager.h"

#include "cmsis_os.h"
#include "main.h"

#include "IMUTask.h"
#include "JudgeTask.h"
#include "RemoteTask.h"
#include "board_params.h"
#include "feature_config.h"

namespace
{
    osThreadId_t s_bootstrap_task_handle = nullptr;
    osThreadId_t s_sensor_task_handle = nullptr;
    osThreadId_t s_comm_task_handle = nullptr;

    const osThreadAttr_t kBootstrapTaskAttributes = {
        .name = "bootstrap",
        .stack_size = 512U * 4U,
        .priority = (osPriority_t)osPriorityAboveNormal,
    };

    const osThreadAttr_t kSensorTaskAttributes = {
        .name = "sensorTask",
        .stack_size = 512U * 4U,
        .priority = (osPriority_t)osPriorityAboveNormal,
    };

    const osThreadAttr_t kCommTaskAttributes = {
        .name = "commTask",
        .stack_size = 768U * 4U,
        .priority = (osPriority_t)osPriorityNormal,
    };

    void SensorTask(void* argument)
    {
        (void)argument;

        for (;;)
        {
            const uint32_t now_ms = HAL_GetTick();

#ifdef ENABLE_IMU
            IMU::imu.Service(now_ms);
#endif

#ifdef ENABLE_REMOTE_UART
            Remote::remote.Service(now_ms);
#endif

            osDelay(1U);
        }
    }

    void CommTask(void* argument)
    {
        (void)argument;

        for (;;)
        {
            const uint32_t now_ms = HAL_GetTick();

            Judge::judge.Service(now_ms);

            osDelay(1U);
        }
    }

    void BootstrapTask(void* argument)
    {
        (void)argument;

#ifdef ENABLE_IMU
        IMU::imu.Init(&IMU_UART);
#endif

#ifdef ENABLE_REMOTE_UART
        Remote::remote.Init(&REMOTE_UART);
#endif

        Judge::judge.Reset();

        s_sensor_task_handle = osThreadNew(SensorTask, nullptr, &kSensorTaskAttributes);
        s_comm_task_handle = osThreadNew(CommTask, nullptr, &kCommTaskAttributes);

        if ((s_sensor_task_handle == nullptr) || (s_comm_task_handle == nullptr))
        {
            Error_Handler();
        }

        osThreadExit();
    }
}  // namespace

void TaskManager_Init(void)
{
    if (s_bootstrap_task_handle != nullptr)
    {
        return;
    }

    s_bootstrap_task_handle = osThreadNew(BootstrapTask, nullptr, &kBootstrapTaskAttributes);
    if (s_bootstrap_task_handle == nullptr)
    {
        Error_Handler();
    }
}

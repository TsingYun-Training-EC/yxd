#include "TaskManager.h"

#include "board_config.h"
#include "feature_config.h"
#include "CANTask.h"
#include "HealthMonitor.h"

#if defined(__GIMBAL__BOARD__)
#include "board_params.h"
#include "IMUTask.h"
#endif

#include "cmsis_os.h"
#include "main.h"
#include "elog.h" // TODO 临时
#include <cassert>

namespace
{
    struct TaskSpec
    {
        const char* name;
        osThreadFunc_t entry;
        uint32_t period_ms;
        uint32_t stack_words;
        osPriority_t priority;
        osThreadId_t handle;
        uint8_t health_id;
    };

    void CanTask(void* argument);
    void BoardLinkTask(void* argument);
    void JudgeTask(void* argument);
    void DebugTask(void* argument);
    void HealthMonitorTask(void* argument);
    void BoardTask(void* argument);

#if defined(__CHASSIS__BOARD__)
    void RemoteTask(void* argument);
    void ChassisTask(void* argument);
    void ShootTask(void* argument);
    void PowerTask(void* argument);
    void UiTask(void* argument);
#endif

#if defined(__GIMBAL__BOARD__)
    void ImuTask(void* argument);
    void GimbalTask(void* argument);
    void AutoAimTask(void* argument);
#endif

    constexpr osPriority_t kPriorityFeedbackBus = osPriorityRealtime;
    constexpr osPriority_t kPriorityHardRealtime = osPriorityHigh;
    constexpr osPriority_t kPriorityControl = osPriorityAboveNormal;
    constexpr osPriority_t kPriorityService = osPriorityNormal;
    constexpr osPriority_t kPriorityMonitor = osPriorityBelowNormal;
    constexpr osPriority_t kPriorityBackground = osPriorityLow;

    TaskSpec s_can_task = {"CanTask", CanTask, 1U, 512U, kPriorityFeedbackBus, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_health_task = {"HealthTask", HealthMonitorTask, 10U, 512U, kPriorityMonitor, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_debug_task = {"DebugTask", DebugTask, 20U, 512U, kPriorityBackground, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_board_task = {"BoardTask", BoardTask, 100U, 256U, kPriorityBackground, nullptr, HEALTH_MONITOR_INVALID_ID};

#if defined(__CHASSIS__BOARD__)
    TaskSpec s_remote_task = {"RemoteTask", RemoteTask, 1U, 512U, kPriorityHardRealtime, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_boardlink_task = {"BoardLinkTask", BoardLinkTask, 1U, 512U, kPriorityHardRealtime, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_chassis_task = {"ChassisTask", ChassisTask, 1U, 768U, kPriorityHardRealtime, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_shoot_task = {"ShootTask", ShootTask, 1U, 768U, kPriorityControl, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_power_task = {"PowerTask", PowerTask, 2U, 512U, kPriorityControl, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_judge_task = {"JudgeTask", JudgeTask, 2U, 768U, kPriorityService, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_ui_task = {"UiTask", UiTask, 20U, 768U, kPriorityBackground, nullptr, HEALTH_MONITOR_INVALID_ID};
#endif

#if defined(__GIMBAL__BOARD__)
    TaskSpec s_imu_task = {"ImuTask", ImuTask, 1U, 512U, kPriorityFeedbackBus, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_boardlink_task = {"BoardLinkTask", BoardLinkTask, 1U, 512U, kPriorityHardRealtime, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_gimbal_task = {"GimbalTask", GimbalTask, 1U, 768U, kPriorityHardRealtime, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_autoaim_task = {"AutoAimTask", AutoAimTask, 2U, 768U, kPriorityControl, nullptr, HEALTH_MONITOR_INVALID_ID};
    TaskSpec s_judge_task = {"JudgeTask", JudgeTask, 2U, 768U, kPriorityService, nullptr, HEALTH_MONITOR_INVALID_ID};
#endif

    uint32_t GetHealthTimeoutMs(const TaskSpec& task)
    {
        uint32_t timeout = task.period_ms * 5U;
        if (timeout < 20U)
        {
            timeout = 20U;
        }
        return timeout;
    }

    void CreateTask(TaskSpec& task)
    {
        osThreadAttr_t attr = {};
        attr.name = task.name;
        attr.stack_size = task.stack_words * 4U;
        attr.priority = task.priority;

        task.handle = osThreadNew(task.entry, &task, &attr);
        task.health_id = HealthMonitor::monitor.RegisterTask(task.name, GetHealthTimeoutMs(task), task.handle);
    }

    void Kick(TaskSpec* task)
    {
        if ((task != nullptr) && (task->health_id != HEALTH_MONITOR_INVALID_ID))
        {
            HealthMonitor::monitor.Kick(task->health_id);
        }
    }

    void DelayPeriod(TaskSpec* task)
    {
        const uint32_t period = (task == nullptr || task->period_ms == 0U) ? 1U : task->period_ms;
        osDelay(period);
    }

    void CanTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            CAN_Service(1U);
            Kick(task);
            DelayPeriod(task);
        }
    }

#if defined(__CHASSIS__BOARD__)
    void RemoteTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            // 1 kHz: remote receiver service and control-source decode.
            Kick(task);
            DelayPeriod(task);
        }
    }
#endif

    void BoardLinkTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            // 1 kHz: chassis <-> gimbal board link pack/unpack.
            Kick(task);
            DelayPeriod(task);
        }
    }

#if defined(__GIMBAL__BOARD__)
    void ImuTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        IMU::imu.Init(&IMU_UART);

        for (;;)
        {
            // 1 kHz: IMU receive, attitude update, and gimbal feedback publish.
            IMU::imu.Service(HAL_GetTick());
            Kick(task);
            DelayPeriod(task);
        }
    }

    void GimbalTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            // 1 kHz: pitch/yaw mode solve, PID update, and motor command send.
            Kick(task);
            DelayPeriod(task);
        }
    }
#endif

#if defined(__CHASSIS__BOARD__)
    void ChassisTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            // 1 kHz: chassis mode solve, power-limited velocity solve, and wheel control.
            Kick(task);
            DelayPeriod(task);
        }
    }

    void ShootTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            // 1 kHz: friction wheels, feeder, heat protection, and anti-jam state machine.
            Kick(task);
            DelayPeriod(task);
        }
    }

    void PowerTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            // 500 Hz: super-cap service and chassis power limit strategy.
            Kick(task);
            DelayPeriod(task);
        }
    }
#endif

    void JudgeTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            // 500 Hz: referee RX/TX service and key-mouse data refresh.
            Kick(task);
            DelayPeriod(task);
        }
    }

#if defined(__GIMBAL__BOARD__)
    void AutoAimTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            // 500 Hz: mini-PC receive/transmit and auto-aim command bridge.
            Kick(task);
            DelayPeriod(task);
        }
    }
#endif

#if defined(__CHASSIS__BOARD__)
    void UiTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            // 50 Hz: UI data aggregation and referee UI frame send.
            Kick(task);
            DelayPeriod(task);
        }
    }
#endif

    void DebugTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            // 100 Hz: debug variable publish and debug command service.
            Kick(task);
            DelayPeriod(task);

            // TODO 临时
            elog_info("Chassis", "Test log");
            elog_warn("Chassis", "Test warn log");
            elog_error("Chassis", "Test error log");

            if (HAL_GetTick() > 20000)
            {
                assert(false);
            }
        }
    }

    void HealthMonitorTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            Kick(task);
            HealthMonitor::monitor.Service(HAL_GetTick());
            DelayPeriod(task);
        }
    }

    void BoardTask(void* argument)
    {
        TaskSpec* task = static_cast<TaskSpec*>(argument);

        for (;;)
        {
            // 10 Hz: board-level LED, buzzer, power rail and coarse status indication.
            Kick(task);
            DelayPeriod(task);
        }
    }
}  // namespace

extern "C" void TaskManager_Init(void)
{
    HealthMonitor::monitor.Init();
    CAN_Init();

    CreateTask(s_can_task);
    CreateTask(s_health_task);
    CreateTask(s_debug_task);
    CreateTask(s_board_task);

#if defined(__CHASSIS__BOARD__)
    CreateTask(s_remote_task);
    CreateTask(s_boardlink_task);
    CreateTask(s_chassis_task);
    CreateTask(s_shoot_task);
    CreateTask(s_power_task);
    CreateTask(s_judge_task);
    CreateTask(s_ui_task);
#endif

#if defined(__GIMBAL__BOARD__)
    CreateTask(s_boardlink_task);
    CreateTask(s_imu_task);
    CreateTask(s_gimbal_task);
    CreateTask(s_autoaim_task);
    CreateTask(s_judge_task);
#endif
}

#include "TaskUtility.h"

#include "CANTask.h"
#include "TaskManager.h"
#include "elog.h"
#include "MotorTask_DJI.h"

#pragma region System Tasks

/**
 * @brief CAN总线任务 服务函数
 */
void CanTask_Service(uint32_t)
{
    Motor_DJI::Service_MotorControl();
    CAN_Service(0);
}

/**
 * @brief 初始化系统任务
 */
void SystemTasks_Init()
{
    HealthMonitor::monitor.Init();

    CAN_Init();

    Motor_DJI::Static_Init();

    constexpr TaskPara CanTask_para = {.period_ms = 1, .stack_words = 512, .priority = kPriorityFeedbackBus};
    static FuncTask CanTask{CanTask_Service, "CanTask", CanTask_para};

    constexpr TaskPara HealthTask_para = {.period_ms = 10, .stack_words = 512, .priority = kPriorityMonitor};
    static ClassTask HealthTask{&HealthMonitor::monitor, "HealthTask", HealthTask_para};

    CanTask.Create();
    HealthTask.Create();
}

#pragma endregion

#pragma region Device Tasks

uint32_t test_var = 0;

void TestTaskService(uint32_t now_ms)
{
    test_var = HAL_GetTick();
}

/**
 * @brief 初始化设备驱动任务
 */
void DeviceTasks_Init()
{
    constexpr TaskPara TestTask_para = {.period_ms = 1, .stack_words = 512, .priority = kPriorityMonitor};
    static FuncTask TestTask{TestTaskService, "TestTask", TestTask_para};
    TestTask.Create();
}

#pragma endregion

#pragma region App Tasks

/**
 * @brief 初始化应用层任务
 */
void AppTasks_Init()
{
}

#pragma endregion

/**
 * @brief 初始化所有任务
 */
void Tasks_Init()
{
    elog_info("System", "Task initialization begin");

    SystemTasks_Init();
    DeviceTasks_Init();
    AppTasks_Init();

    elog_info("System", "Task initialization complete");
}

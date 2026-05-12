#include "TaskUtility.h"

#include "CANTask.h"
#include "TaskManager.h"
#include "elog.h"

/**
 * @brief 初始化系统任务
 */
void SystemTasks_Init()
{
    HealthMonitor::monitor.Init();

    CAN_Init();

    constexpr TaskPara CanTask_para = {.period_ms = 1, .stack_words = 512, .priority = kPriorityFeedbackBus};
    auto CanTask_func = [](uint32_t)
    {
        CAN_Service(1);
    };
    static FuncTask CanTask{CanTask_func, "CanTask", CanTask_para};

    constexpr TaskPara HealthTask_para = {.period_ms = 10, .stack_words = 512, .priority = kPriorityMonitor};
    static ClassTask HealthTask{&HealthMonitor::monitor, "HealthTask", HealthTask_para};

    CanTask.Create();
    HealthTask.Create();
}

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

/**
 * @brief 初始化应用层任务
 */
void AppTasks_Init()
{
}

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

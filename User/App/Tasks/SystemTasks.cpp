#include "Tasks.h"

#include "Health.h"
#include "CANTask.h"
#include "TaskManager.h"
#include "MotorTask.h"
#include "StopMode.h"
#include "Plot.h"
#include "Judge.h"
#include "PreciseTime.h"

void CANTask_Service(uint32_t now_ms)
{
    const uint32_t started = DWT->CYCCNT;
    MotorTask_Service(now_ms);

    CAN_Service(0);

    DWT_OverflowDetect();
    CAN_RecordTaskDuration(static_cast<uint32_t>(uint64_t(DWT->CYCCNT - started) * 1000000U / SystemCoreClock));
}

constexpr TaskPara CANTask_Para = {
    .period_ms = 1,
    .stack_words = 2048,
    .priority = kPriorityFeedbackBus
};

void SystemTasks_Init()
{
    // 初始化自检服务
    Health_Init();

    // 初始化CAN总线服务
    if (!CAN_Init())
    {
        Error_Handler();
        return;
    }
    AddTask(CANTask_Service, "CANTask", CANTask_Para);

    // 初始化CAN设备相关服务
    MotorTask_Init();

    // 初始化急停服务
    AddTask(StopMode::stop, "StopModeTask");

    // 初始化绘图服务
    Plot_Init();

    // 初始化裁判系统通信
#if defined(JUDGE_NORMAL) || defined(JUDGE_TRANSMISSION)
    Judge::judge.Init();
    AddTask(Judge::judge, "JudgeTask");
#endif
}

void Tasks_Init()
{
    // 初始化任务
    SystemTasks_Init();
    UserTasks_Init();

    // 将所有任务添加到RTOS调度器
    TaskManager::manager.Start();
}

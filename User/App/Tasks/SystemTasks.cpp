#include "Tasks.h"

#include "Health.h"
#include "CANTask.h"
#include "TaskManager.h"
#include "DJI_Motor_Driver.h"
#include "DM_Motor_Driver.h"
#include "StopMode.h"
#include "Plot.h"
#include "Judge.h"

void CANTask_Service(uint32_t)
{
    DJI_Motor_Driver::Static_Service();
    DM_Motor_Driver::Static_Service();

    CAN_Service(0);
}

constexpr TaskPara CANTask_Para = {
    .period_ms = 1,
    .stack_words = 1024,
    .priority = kPriorityFeedbackBus
};

void SystemTasks_Init()
{
    // 初始化自检服务
    Health_Init();

    // 初始化CAN总线服务
    CAN_Init();
    AddTask(CANTask_Service, "CANTask", CANTask_Para);

    // 初始化CAN设备相关服务
    DJI_Motor_Driver::Static_Init();
    DM_Motor_Driver::Static_Init();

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

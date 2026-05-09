#pragma once

#include "cmsis_os2.h"

#ifdef __cplusplus
extern "C"
{
#endif

    void TaskManager_Init(void);

#ifdef __cplusplus
}

constexpr osPriority_t kPriorityFeedbackBus = osPriorityRealtime;  // 总线反馈任务 (1)
constexpr osPriority_t kPriorityHardRealtime = osPriorityHigh;     // 硬实时任务 (2)
constexpr osPriority_t kPriorityControl = osPriorityAboveNormal;   // 控制任务 (3)
constexpr osPriority_t kPriorityService = osPriorityNormal;        // 服务任务 (4)
constexpr osPriority_t kPriorityMonitor = osPriorityBelowNormal;   // 监视任务 (5)
constexpr osPriority_t kPriorityBackground = osPriorityLow;        // 后台任务 (6)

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

void CreateTaskEx(TaskSpec& task, void* task_argument);

void CreateTask(TaskSpec& task);

void Kick(TaskSpec* task);

void DelayPeriod(TaskSpec* task);

#endif

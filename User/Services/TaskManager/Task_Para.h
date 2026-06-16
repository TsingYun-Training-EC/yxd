#ifndef TASK_PARA_H
#define TASK_PARA_H

#include "cmsis_os2.h"

constexpr osPriority_t kPriorityFeedbackBus = osPriorityRealtime;  // 总线反馈任务 (1)
constexpr osPriority_t kPriorityHardRealtime = osPriorityHigh;     // 硬实时任务 (2)
constexpr osPriority_t kPriorityControl = osPriorityAboveNormal;   // 控制任务 (3)
constexpr osPriority_t kPriorityService = osPriorityNormal;        // 服务任务 (4)
constexpr osPriority_t kPriorityMonitor = osPriorityBelowNormal;   // 监视任务 (5)
constexpr osPriority_t kPriorityBackground = osPriorityLow;        // 后台任务 (6)

/**
 * @brief 任务参数
 */
struct TaskPara
{
    uint32_t period_ms = 1;                    // 执行周期 (ms)
    uint32_t stack_words = 512;                // 栈大小 (单位：字长，即4Byte)
    osPriority_t priority = kPriorityService;  // 优先级
    uint32_t timeout = 1000;                   // 服务超时时间 (ms)
    bool bypass_health_check = false;          // 是否跳过自检
};

#endif  // TASK_PARA_H

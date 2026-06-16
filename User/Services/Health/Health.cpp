#include "Health.h"

#include "TaskManager.h"
#include "FreeRTOS.h"
#include "task.h"
#include "elog.h"
#include "Debug_Config.h"
#include "IRQ.h"

void Health_Init()
{
#ifdef ENABLE_HEALTH_CHECK
    constexpr TaskPara para = {
        .period_ms = HEALTH_CHECK_INTERVAL,
        .stack_words = 512,
        .priority = kPriorityBackground,
        .timeout = 0,
        .bypass_health_check = true
    };
    AddTask(Health_Service, "HealthTask", para);
#endif
}

/**
 * @brief 执行最高栈水位检查
 * @param task 任务对象
 */
void Health_StackWatermarkCheck(const TaskInfo& task)
{
    // 最高栈水位: 任务运行过程中，栈最小剩余大小
    auto high_watermark = uxTaskGetStackHighWaterMark((TaskHandle_t)task.thread_handle);

    if (high_watermark == 0)  // 已发生栈溢出
    {
        elog_error("Health", "Task %s stack overflow: %d", task.name, (int)task.para.stack_words);

#ifdef HALT_ON_TASK_STACK_OVERFLOW
        assert(false && "Task stack overflow");
#endif
    }
    else if (task.para.stack_words - high_watermark > task.para.stack_words * STACK_WATERMARK_WARN_THRESHOLD)  // 超过警戒值
    {
        elog_warn("Health", "Task %s dangerous stack watermark: %d/%d", task.name, (int)high_watermark, (int)task.para.stack_words);
    }
}

/**
 * @brief 执行服务函数超时检查
 * @param task 任务对象
 */
void Health_ServiceTimeoutCheck(const TaskInfo& task)
{
    if (task.para.timeout == 0)
        return;

    uint32_t last_service_time;
    DISABLE_IRQ
    {
        last_service_time = task.last_service_time;
    }

    int service_time = (int)osKernelGetTickCount() - (int)last_service_time - (int)task.para.period_ms;
    if (service_time > (int)task.para.timeout)
    {
        elog_warn("Health", "Task %s service timeout: %dms/%dms", task.name, service_time, (int)task.para.timeout);
    }
}

void Health_Service(uint32_t)
{
    auto& manager = TaskManager::manager;
    if (!manager.started)
        return;

    for (size_t i = 0; i < manager.task_n; i++)
    {
        auto& task = manager.tasks[i];
        if (task.para.bypass_health_check)
            continue;

#ifdef ENABLE_STACK_WATERMARK_CHECK
        Health_StackWatermarkCheck(task);
#endif

#ifdef ENABLE_SERVICE_TIME_CHECK
        Health_ServiceTimeoutCheck(task);
#endif

        // 调用自定义自检逻辑
#ifdef ENABLE_CUSTOM_HEALTH_CHECK
        if (task.health_check_func != nullptr)
        {
            (*task.health_check_func)(task.context);
        }
#endif

        osDelay(HEALTH_CHECK_ITEM_INTERVAL);
    }
}

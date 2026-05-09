#include "TaskManager.h"

#include "cmsis_os.h"
#include "HealthMonitor.h"

uint32_t GetHealthTimeoutMs(const TaskSpec& task)
{
    uint32_t timeout = task.period_ms * 5U;
    if (timeout < 20U)
    {
        timeout = 20U;
    }
    return timeout;
}

void CreateTaskEx(TaskSpec& task, void* task_argument)
{
    osThreadAttr_t attr = {};
    attr.name = task.name;
    attr.stack_size = task.stack_words * 4U;
    attr.priority = task.priority;

    task.handle = osThreadNew(task.entry, task_argument, &attr);
    task.health_id = HealthMonitor::monitor.RegisterTask(task.name, GetHealthTimeoutMs(task), task.handle);
}

void CreateTask(TaskSpec& task)
{
    CreateTaskEx(task, &task);
}

void Kick(TaskSpec* task)
{
    if (task != nullptr && task->health_id != HEALTH_MONITOR_INVALID_ID)
    {
        HealthMonitor::monitor.Kick(task->health_id);
    }
}

void DelayPeriod(TaskSpec* task)
{
    const uint32_t period = (task == nullptr || task->period_ms == 0U) ? 1U : task->period_ms;
    osDelay(period);
}

extern void Tasks_Init();

extern "C" void TaskManager_Init(void)
{
    Tasks_Init();
}

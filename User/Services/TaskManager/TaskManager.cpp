#include "TaskManager.h"

#include <cassert>
#include "IRQ.h"
#include "Debug_Config.h"
#include "Task_Config.h"

void TaskManager::Add(const TaskInfo& task_)
{
    assert(!started);

    assert(task_.para.period_ms > 0);

#ifdef USE_STRICT_CHECK
    // 任务栈大小低于推荐的最低值
    assert(task_.para.stack_words >= RECOMMENDED_TASK_STACK_WORDS_MIN);
#endif

    // 保存任务信息
    assert(task_n < TASK_MAX_N);
    tasks[task_n++] = task_;
}

void TaskManager::Start()
{
    assert(!started);

    for (size_t i = 0; i < task_n; i++)
    {
        auto& task = tasks[i];

        osThreadAttr_t attr = {
            .name = task.name,
            .stack_size = task.para.stack_words * sizeof(StackType_t),
            .priority = task.para.priority,
        };

        task.thread_handle = osThreadNew(ThreadEntry, &task, &attr);
        assert(task.thread_handle != nullptr);
    }

    started = true;
}

[[noreturn]] void __attribute__((stack_protect)) TaskManager::ThreadEntry(void* arguments)
{
    TaskInfo* task = (TaskInfo*)arguments;
    uint32_t prev_wake_time = osKernelGetTickCount();

    while (true)
    {
        // 记录服务开始时间
        uint32_t now_ms = osKernelGetTickCount();
        task->last_service_time = now_ms;

        // 调用服务函数
        if (task->service_func != nullptr)
        {
            (*task->service_func)(task->context, now_ms);
        }

        // 调用系统延时，移交控制权
        vTaskDelayUntil(&prev_wake_time, task->para.period_ms);
    }
}

TaskManager TaskManager::manager{};

void AddTask(TaskFunc* task_func, const char* name, const TaskPara& para)
{
    // 服务函数
    auto service_func = [](void* context, uint32_t now_ms) -> void
    {
        TaskFunc* task_func = (TaskFunc*)context;
        (*task_func)(now_ms);
    };

    // 填写参数，创建任务
    TaskInfo task = {
        .name = name,
        .para = para,
        .context = (void*)task_func,
        .service_func = service_func,
        .health_check_func = nullptr,
    };
    TaskManager::manager.Add(task);
}

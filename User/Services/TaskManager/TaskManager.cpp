#include "TaskManager.h"

#include <cassert>
#include "IRQ.h"
#include "Debug_Config.h"
#include "Task_Config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Driver_math.h"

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
            .stack_size = task.para.stack_words * sizeof(StackType_t) + 64,  // 留空间用于栈底禁止访问区域，做溢出检测 (32B MPU Region + padding)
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

/**
 * @brief 更新任务栈底保护区域 (RTOS任务切换钩子函数)
 * @brief 被traceTASK_SWITCHED_IN()调用
 */
extern "C" void TaskStackGuard_Update()
{
    extern void* volatile pxCurrentTCB;  // 指向内核当前任务控制块
    if (pxCurrentTCB == nullptr)
        return;
    StackType_t* pxEndOfStack = *((StackType_t**)pxCurrentTCB + 12);  // 栈底指针 (在TCB结构体的偏移量为48)

    // 计算禁止访问区域的起始地址 (32字节对齐)
    uint32_t base_addr = (uint32_t)pxEndOfStack + 32;
    if (base_addr % 32 != 0)
        base_addr = base_addr / 32 * 32 + 32;

    // 栈底32B空间，配置禁止一切访问 (MPU Region 4)
    MPU_Region_InitTypeDef MPU_InitStruct{};

    MPU_InitStruct.Enable = MPU_REGION_ENABLE;
    MPU_InitStruct.Number = MPU_REGION_NUMBER4;
    MPU_InitStruct.BaseAddress = base_addr;
    MPU_InitStruct.Size = MPU_REGION_SIZE_32B;
    MPU_InitStruct.SubRegionDisable = 0x0;
    MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
    MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
    MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
    MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
    MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
    MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

    HAL_MPU_ConfigRegion(&MPU_InitStruct);
}

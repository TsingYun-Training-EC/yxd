#ifndef TASK_UTILITY_H
#define TASK_UTILITY_H

#include "TaskManager.h"
#include "HealthMonitor.h"
#include "stm32h7xx_hal.h"
#include <cassert>

/**
 * @brief RTOS任务参数
 */
struct TaskPara
{
    uint32_t period_ms = 1;                    // 执行周期 (ms)
    uint32_t stack_words = 512;                // 栈大小 (单位：字长，即4Byte)
    osPriority_t priority = kPriorityService;  // 优先级
    osThreadId_t handle = nullptr;
    uint8_t health_id = HEALTH_MONITOR_INVALID_ID;
};

/**
 * @brief 任务封装器 (对象形式的任务)
 * @attention 生命周期必须为静态 (全局变量/static变量)
 * @tparam TTask 任务对象 (应实现 void Service(uint32_t now_ms) 函数)
 */
template<typename TTask>
class ClassTask
{
private:
    TaskSpec task_spec;
    TTask* task_instance;

    bool is_created = false;

public:
    /**
     * @brief 任务封装器
     * @param task_instance 任务对象
     * @param name 任务名称
     * @param para 任务参数
     */
    ClassTask(TTask* task_instance, const char* name, const TaskPara& para = TaskPara{})
    {
        this->task_instance = task_instance;

        // 任务入口函数 (传给RTOS)
        auto entry_func = [](void* argument) -> void [[noreturn]]
        {
            ClassTask* initializer = (ClassTask*)argument;

            while (true)
            {
                Kick(&initializer->task_spec);
                initializer->task_instance->Service(HAL_GetTick());
                DelayPeriod(&initializer->task_spec);
            }
        };

        // 任务参数
        task_spec = {
            .name = name,
            .entry = entry_func,
            .period_ms = para.period_ms,
            .stack_words = para.stack_words,
            .priority = para.priority,
            .handle = para.handle,
            .health_id = para.health_id
        };
    }

    /**
     * @brief 创建任务 (将任务添加到RTOS)
     */
    void Create()
    {
        assert(!is_created);
        is_created = true;

        CreateTaskEx(task_spec, this);
    }

    ClassTask(const ClassTask&) = delete;
    ClassTask(ClassTask&&) = delete;
    ~ClassTask()
    {
        assert(false);
    }
};

using TaskServiceFunction = void(uint32_t now_ms);

/**
 * @brief 任务封装器 (函数形式的任务)
 * @attention 生命周期必须为静态 (全局变量/static变量)
 */
class FuncTask
{
private:
    TaskSpec task_spec;
    TaskServiceFunction* task_function;

    bool is_created = false;

public:
    /**
     * @brief 任务封装器
     * @param task_function 任务函数
     * @param name 任务名称
     * @param para 任务参数
     */
    FuncTask(TaskServiceFunction* task_function, const char* name, const TaskPara& para = TaskPara{})
    {
        this->task_function = task_function;

        // 任务入口函数 (传给RTOS)
        auto entry_func = [](void* argument) -> void [[noreturn]]
        {
            auto initializer = (FuncTask*)argument;

            while (true)
            {
                Kick(&initializer->task_spec);
                (*initializer->task_function)(HAL_GetTick());
                DelayPeriod(&initializer->task_spec);
            }
        };

        // 任务参数
        task_spec = {
            .name = name,
            .entry = entry_func,
            .period_ms = para.period_ms,
            .stack_words = para.stack_words,
            .priority = para.priority,
            .handle = para.handle,
            .health_id = para.health_id
        };
    }

    /**
     * @brief 创建任务 (将任务添加到RTOS)
     */
    void Create()
    {
        assert(!is_created);
        is_created = true;

        CreateTaskEx(task_spec, this);
    }

    FuncTask(const FuncTask&) = delete;
    FuncTask(FuncTask&&) = delete;
    ~FuncTask()
    {
        assert(false);
    }
};

#endif  // TASK_UTILITY_H

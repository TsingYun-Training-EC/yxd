#ifndef TASK_MANAGER_H
#define TASK_MANAGER_H

#include <cstdint>
#include <atomic>
#include "Task_Para.h"
#include "Task_Config.h"

using ServiceFunc = void(void* context, uint32_t now_ms);
using HealthCheckFunc = bool(void* context);

/**
 * @brief 任务信息
 */
struct TaskInfo
{
    const char* name = nullptr;  // 任务名称
    TaskPara para{};             // 任务参数

    void* context = nullptr;                       // 上下文指针
    ServiceFunc* service_func = nullptr;           // 服务函数
    HealthCheckFunc* health_check_func = nullptr;  // 自检函数

    osThreadId_t thread_handle;      // RTOS任务句柄
    uint32_t last_service_time = 0;  // 上次完成Service()的时间 (tick)
};

/**
 * @brief 任务管理器
 */
class TaskManager
{
private:
    TaskInfo tasks[TASK_MAX_N]{};  // 任务信息列表
    size_t task_n = 0;             // 任务数量

    bool started = false;

public:
    void Add(const TaskInfo& task_);

    void Start();

    friend void Health_Service(uint32_t);

private:
    /**
     * @brief RTOS任务入口函数
     * @param arguments 任务参数指针
     */
    [[noreturn]] static void ThreadEntry(void* arguments);

public:
    static TaskManager manager;
};

using TaskFunc = void(uint32_t now_ms);

/**
 * @brief 创建一个任务
 * @param task_func 任务函数
 * @param name 任务名称
 * @param para 任务参数
 */
void AddTask(TaskFunc* task_func, const char* name, const TaskPara& para);

/**
 * @brief 创建一个任务
 * @details 任务对象应当实现: Service(uint32_t now_ms), HealthCheck() -> bool, GetTaskPara() -> TaskPara
 * @tparam TInstance 任务对象类型
 * @param instance 任务对象
 * @param name 任务名称
 */
template<typename TInstance>
void AddTask(TInstance& instance, const char* name)
{
    // 服务函数
    auto service_func = [](void* context, uint32_t now_ms) -> void
    {
        TInstance* instance = (TInstance*)context;
        instance->Service(now_ms);
    };

    // 自检函数
    auto health_check_func = [](void* context) -> bool
    {
        TInstance* instance = (TInstance*)context;
        return instance->HealthCheck();
    };

    // 填写参数，创建任务
    TaskInfo task = {
        .name = name,
        .para = instance.GetTaskPara(),
        .context = &instance,
        .service_func = service_func,
        .health_check_func = health_check_func,
    };
    TaskManager::manager.Add(task);
}

#endif  // TASK_MANAGER_H

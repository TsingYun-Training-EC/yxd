#ifndef IRQ_H
#define IRQ_H

#include "stm32h7xx.h"
#include "FreeRTOS.h"
#include "task.h"
#include "ContextType.h"

/**
 * @brief 临界区保护类
 * @details 通过RAII机制实现自动临界区保护
 */
class DisableIRQ_Guard
{
private:
    uint32_t primask;

public:
    DisableIRQ_Guard()
    {
        primask = __get_PRIMASK();
        __disable_irq();
    }

    ~DisableIRQ_Guard()
    {
        __set_PRIMASK(primask);
    }

    DisableIRQ_Guard(const DisableIRQ_Guard&) = delete;
    DisableIRQ_Guard(DisableIRQ_Guard&&) = delete;
};

/**
 * @brief 临界区保护 (屏蔽所有中断)
 * @details
 * 用法: \n
 * DISABLE_IRQ { \n
 *     // 临界区操作... \n
 * }
 */
#define DISABLE_IRQ if (auto __g = DisableIRQ_Guard{}; true)

class TaskCritical_Guard
{
private:
    UBaseType_t uxSavedStatus;
    ContextType ctx_type;

public:
    TaskCritical_Guard()
    {
        ctx_type = GetContextType();
        if (ctx_type == ContextType::ISR)
        {
            uxSavedStatus = taskENTER_CRITICAL_FROM_ISR();
        }
        else if (ctx_type == ContextType::Task)
        {
            taskENTER_CRITICAL();
        }
    }

    ~TaskCritical_Guard()
    {
        if (ctx_type == ContextType::ISR)
        {
            taskEXIT_CRITICAL_FROM_ISR(uxSavedStatus);
        }
        else if (ctx_type == ContextType::Task)
        {
            taskEXIT_CRITICAL();
        }
    }
};

/**
 * @brief RTOS临界区保护
 * @details
 * 用法: \n
 * TASK_CRITICAL { \n
 *     // 临界区操作... \n
 * }
 */
#define TASK_CRITICAL if (auto __g = TaskCritical_Guard{}; true)

#endif  // IRQ_H

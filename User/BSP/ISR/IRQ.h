#ifndef IRQ_H
#define IRQ_H

#include "stm32h7xx.h"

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
 * @brief 临界区保护 (暂时禁用IRQ)
 * @details
 * 用法: \n
 * DISABLE_IRQ { \n
 *     // 临界区操作... \n
 * }
 */
#define DISABLE_IRQ if (auto __g = DisableIRQ_Guard{}; true)

#endif  // IRQ_H

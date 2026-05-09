#include "freertos.h"
#include "task.h"
#include "stm32h7xx.h"

uint32_t HAL_GetTick()
{
    // RTOS会强制将SysTick定时器的优先级设为最低，导致原版HAL_GetTick()无法正确获取时间
    // 为保持兼容性，利用RTOS提供的API重新实现本函数

    if (__get_IPSR() != 0)  // 中断上下文
    {
        return xTaskGetTickCountFromISR();
    }
    else
    {
        return xTaskGetTickCount();
    }
}
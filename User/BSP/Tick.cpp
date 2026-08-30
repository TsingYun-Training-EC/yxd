#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx.h"

uint32_t HAL_GetTick()
{
    // RTOS会强制将SysTick定时器的优先级设为最低，导致原版HAL_GetTick()无法正确获取时间
    // 为保持兼容性，利用RTOS提供的API重新实现本函数
    // 但在调度器启动前，HAL外设初始化仍会依赖HAL tick做超时判断，此时不能读取RTOS tick。

    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        return osKernelGetTickCount();
    }

    return uwTick;
}

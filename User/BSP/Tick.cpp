#include "freertos.h"
#include "task.h"
#include "stm32h7xx.h"

uint32_t HAL_GetTick()
{
    if (__get_IPSR() != 0)
    {
        return xTaskGetTickCountFromISR();
    }
    else
    {
        return xTaskGetTickCount();
    }
}
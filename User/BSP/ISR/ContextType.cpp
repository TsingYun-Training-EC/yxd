#include "ContextType.h"

#include "stm32h7xx.h"
#include "FreeRTOS.h"
#include "task.h"

ContextType GetContextType()
{
    if (__get_IPSR() != 0)
        return ContextType::ISR;
    else if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)
        return ContextType::Init;
    else
        return ContextType::Task;
}

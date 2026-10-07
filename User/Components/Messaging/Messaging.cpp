#include "Messaging.h"

#include "stm32h7xx_hal.h"
#include "ContextType.h"

uint32_t GetMessagingTimestamp()
{
    return HAL_GetTick();
}

bool IsMallocAllowed()
{
    return GetContextType() == ContextType::Init;
}

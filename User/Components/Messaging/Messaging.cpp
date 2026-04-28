#include "Messaging.h"

#include "stm32h7xx_hal.h"

uint32_t GetMessagingTimestamp()
{
    return HAL_GetTick();
}

#include "User_main.h"
#include "TaskManager.h"
#include "Driver_RTT.h"
#include "Logging.h"
#include "stm32h7xx_hal.h"
#include "Tasks.h"
#include "PreciseTime.h"
#include "usage_report.h"

void __attribute__((stack_protect)) User_Main(void)
{
    // 使能板载供电
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_14, GPIO_PIN_SET);

    RTT_Init();
    Logging_Init();

    Tasks_Init();

    DWT_Init();

    Memory_ReportUsage();
}

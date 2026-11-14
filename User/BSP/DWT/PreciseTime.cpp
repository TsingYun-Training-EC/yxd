#include "PreciseTime.h"

#include "IRQ.h"
#include "stm32h7xx.h"

static float cycles_per_us = 0.0f;
static uint32_t cycles_per_us_int = 0;

uint32_t last_dwt_cyccnt_low = 0;
uint32_t dwt_cyccnt_high = 0;

void DWT_Init()
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    cycles_per_us = (float)SystemCoreClock / 1e6f;
    cycles_per_us_int = SystemCoreClock / 1000000;
    last_dwt_cyccnt_low = dwt_cyccnt_high = 0;
}

void DWT_OverflowDetect()
{
    TASK_CRITICAL
    {
        uint32_t cyccnt_low = DWT->CYCCNT;
        if (cyccnt_low < last_dwt_cyccnt_low)  // 检测CYCCNT是否发生溢出
            dwt_cyccnt_high++;

        last_dwt_cyccnt_low = cyccnt_low;
    }
}

uint64_t DWT_GetTotalCycles()
{
    DWT_OverflowDetect();

    TASK_CRITICAL
    {
        uint32_t cyccnt_low = DWT->CYCCNT;
        return (uint64_t)dwt_cyccnt_high << 32 | cyccnt_low;
    }
}

uint64_t PreciseTime_Us()
{
    return DWT_GetTotalCycles() / cycles_per_us_int;
}

float PreciseTime()
{
    return (float)DWT_GetTotalCycles() / cycles_per_us / 1000.0f;
}

#include "usage_report.h"

#include "elog.h"
#include "FreeRTOS.h"
#include "dma_memory.h"

extern uint8_t __heap_base;   // Symbol defined in the linker script
extern uint8_t __heap_limit;  // Symbol defined in the linker script

extern uint8_t *__sbrk_heap_end;

void Memory_ReportUsage_Single(const char* name, size_t used, size_t total)
{
    float percentage = (float)used / (float)total * 100.0f;
    elog_info("MemUsage", "%s: %.2fKB used / %.2fKB total (%.2f%%)", name, used / 1024.0f, total / 1024.0f, percentage);
}

void Memory_ReportUsage()
{
    elog_info("MemUsage", "--- Memory Usage after Init ---");
    Memory_ReportUsage_Single("RTOS heap", configTOTAL_HEAP_SIZE - xPortGetMinimumEverFreeHeapSize(), configTOTAL_HEAP_SIZE);
    Memory_ReportUsage_Single("newlib heap", (size_t)__sbrk_heap_end - (uint32_t)&__heap_base, (size_t)&__heap_limit - (size_t)&__heap_base);
    Memory_ReportUsage_Single("DMA memory", g_DMABuffer_N, g_DMABuffer_Size);
}

#include "ErrorHandling.h"

#include <cassert>
#include "elog.h"
#include "main.h"
#include "Driver_RTT.h"
#include "freertos.h"
#include "task.h"
#include "portmacro.h"

/**
 * @brief Error_Handler() 自定义处理逻辑
 */
[[noreturn]] void User_Error_Handler()
{
    __disable_irq();

    if (!RTT_Initialized)
    {
        goto skip_log;
    }

    RTT_Flush();

    // 精神状态一定要好（）
    elog_error("Error_Handler", "Congratulations! Welcome to Error_Handler() :(");
    RTT_Flush();

    // 反馈当前上下文类型
    if (__get_IPSR() != 0)
    {
        elog_error("Error_Handler", "- Context: ISR");
    }
    else if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)
    {
        elog_error("Error_Handler", "- Context: Init");
    }
    else if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)
    {
        elog_error("Error_Handler", "- Context: Task");
        RTT_Flush();

        auto task_handle = xTaskGetCurrentTaskHandle();
        const char *task_name = pcTaskGetName(task_handle);
        elog_error("Error_Handler", "- Task: %s", task_name);
    }
    else
    {
        elog_error("Error_Handler", "- Context: Unknown");
    }

    RTT_Flush();

    skip_log:

    __disable_irq();
    while (true)
    {
    }
}

/**
 * @brief 断言失败自定义处理逻辑
 */
void __assert_func(const char* file, int line, const char* func, const char* expression)
{
    __disable_irq();

    if (!RTT_Initialized)
    {
        goto skip_log;
    }

    RTT_Flush();
    elog_output(ELOG_LVL_ASSERT, "Assert", "", "", 0, "Assert failed: \"%s\"", expression);
    RTT_Flush();
    elog_output(ELOG_LVL_ASSERT, "Assert", "", "", 0, "- File: %s", file);
    RTT_Flush();
    elog_output(ELOG_LVL_ASSERT, "Assert", "", "", 0, "- Line: %d", line);
    RTT_Flush();
    elog_output(ELOG_LVL_ASSERT, "Assert", "", "", 0, "- Func: %s", func);
    RTT_Flush();

    skip_log:
    Error_Handler();
}

#include "ErrorHandling.h"

#include <cassert>
#include <cstdio>
#include <cstring>
#include "elog.h"
#include "main.h"
#include "Driver_RTT.h"
#include "FreeRTOS.h"
#include "task.h"
#include "portmacro.h"

char Error_Message[512] = "Unknown";

bool Is_Handling_Error = false;
bool Has_Assertion_Error = false;

/**
 * @brief Error_Handler() 自定义处理逻辑
 */
void User_Error_Handler()
{
    __disable_irq();

    if (Is_Handling_Error)
    {
        return;
    }
    Is_Handling_Error = true;

    if (!RTT_Initialized)
    {
        return;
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
        const char* task_name = pcTaskGetName(task_handle);
        elog_error("Error_Handler", "- Task: %s", task_name);
    }
    else
    {
        elog_error("Error_Handler", "- Context: Unknown");
    }

    RTT_Flush();
}

/**
 * @brief 断言失败自定义处理逻辑
 */
void __assert_func(const char* file, int line, const char* func, const char* expression)
{
    __disable_irq();

    if (Has_Assertion_Error)
    {
        goto skip_log;
    }
    Has_Assertion_Error = true;

    std::snprintf(Error_Message, sizeof(Error_Message), "Assert failed: file: %s, line: %d, func: %s, expr: \"%s\"", file, line, func, expression);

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
    elog_output(ELOG_LVL_ASSERT, "Assert", "", "", 0, "- Expr: %s", expression);
    RTT_Flush();

skip_log:
    Error_Handler();
}

uint32_t __stack_chk_guard = 0x20262027;  // 栈溢出保护 magic number

bool Has_StackCheckFail = false;

/**
 * @brief 栈溢出保护处理函数
 */
extern "C" void __stack_chk_fail()
{
    __disable_irq();

    if (Has_StackCheckFail)
        goto skip_log;
    Has_StackCheckFail = true;

    std::strcpy(Error_Message, "Stack overflow detected");

    if (!RTT_Initialized)
        goto skip_log;

    RTT_Flush();
    elog_error("Stack", "Stack overflow detected");
    RTT_Flush();

skip_log:
    Error_Handler();
}

bool Has_RTOS_StackOverflow = false;

/**
 * @brief RTOS任务栈溢出处理函数
 * @param xTask 任务句柄
 * @param pcTaskName 任务名称
 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    __disable_irq();

    if (Has_RTOS_StackOverflow)
        goto skip_log;
    Has_RTOS_StackOverflow = true;

    std::strcpy(Error_Message, "RTOS stack overflow detected");

    if (!RTT_Initialized)
        goto skip_log;

    RTT_Flush();
    elog_error("Stack", "RTOS detected task stack overflow: %s", pcTaskName);
    RTT_Flush();

skip_log:
    Error_Handler();
}

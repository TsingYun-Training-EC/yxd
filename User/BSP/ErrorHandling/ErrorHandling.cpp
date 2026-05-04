#include "ErrorHandling.h"

#include <cassert>
#include "elog.h"
#include "main.h"
#include "Driver_RTT.h"

/**
 * @brief Error_Handler() 自定义处理逻辑
 */
[[noreturn]] void User_Error_Handler()
{
    // 精神状态一定要好（）
    elog_error("System", "Congratulations! Welcome to Error_Handler() :(");

    // 确保缓冲区中的日志正确输出
    RTT_Flush();

    __disable_irq();
    while (true)
    {
    }
}

/**
 * @brief 断言失败自定义处理逻辑
 */
void __assert_func(const char* file, int line, const char* func, const char* expression) _ATTRIBUTE((__noreturn__))
{
    elog_output(ELOG_LVL_ASSERT, "System", file, func, line, "Assert failed: \"%s\"", expression);

    Error_Handler();
}

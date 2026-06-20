#ifndef CONTEXT_TYPE_H
#define CONTEXT_TYPE_H

/**
 * @brief 上下文类型
 */
enum class ContextType
{
    Init = 0, // 初始化
    Task = 1, // RTOS任务
    ISR = 2 // 中断服务函数
};

/**
 * @brief 判断当前上下文类型
 * @return 上下文类型
 */
ContextType GetContextType();

#endif  // CONTEXT_TYPE_H

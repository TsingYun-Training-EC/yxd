#ifndef DEBUG_CONFIG_H
#define DEBUG_CONFIG_H

/**
 * @brief 开启严格的参数检查
 * @details 启用后会断言检查更多参数的正确性
 * @details 有助于排查一些问题
 */
#define USE_STRICT_CHECK

/*
 * 自检配置
 */

#define ENABLE_HEALTH_CHECK  // 自检总开关

constexpr uint32_t HEALTH_CHECK_INTERVAL = 2000;      // 自检总间隔 (ms)
constexpr uint32_t HEALTH_CHECK_ITEM_INTERVAL = 200;  // 两个自检项目之间的间隔 (ms)

#define ENABLE_STACK_WATERMARK_CHECK                     // 启用任务栈水位检查
#define HALT_ON_TASK_STACK_OVERFLOW                      // 任务发生栈溢出时令程序崩溃
constexpr float STACK_WATERMARK_WARN_THRESHOLD = 0.75f;  // 任务栈水位警告阈值 (已使用栈空间/总分配栈空间 比值)

#define ENABLE_SERVICE_TIME_CHECK  // 启用Service()运行超时检查

#define ENABLE_CUSTOM_HEALTH_CHECK  // 启用各任务自定义的自检逻辑

/*
 * Messaging错误检查配置
 */

#define CHECK_UNREFRESHED_INPUT_ACCESS  // 访问未刷新的消息输入接口时断言失败

/*
 * 调试指令配置
 */

#define ENABLE_DEBUG_COMMAND  // 是否启用调试指令

#endif  // DEBUG_CONFIG_H

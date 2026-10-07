#ifndef LOGGING_CONFIG_H
#define LOGGING_CONFIG_H

/**
 * @brief 启用debug和verbose等级日志的模块列表
 * @details 模块名，一行一个
 */
inline const char* VERBOSE_LOG_MODULES[] = {
    "MyTask",
};

/*
 * 日志输出方式配置
 */

#define LOG_OUTPUT_USE_RTT  // 日志通过RTT输出

#endif  // LOGGING_CONFIG_H

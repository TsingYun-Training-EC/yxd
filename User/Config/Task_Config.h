#ifndef TASK_CONFIG_H
#define TASK_CONFIG_H

#include <cstddef>

constexpr size_t TASK_MAX_N = 32;  // 任务最大数量

constexpr uint32_t RECOMMENDED_TASK_STACK_WORDS_MIN = 512;  // 推荐的任务栈大小下限 (字长)

#endif  // TASK_CONFIG_H

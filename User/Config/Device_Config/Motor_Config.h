#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

#include <cstddef>

#define ENABLE_DM_MOTOR_AUTO_RECOVER  // 启用DM电机错误状态自动恢复

constexpr size_t DM_MOTOR_MAX_N = 16;  // DM电机数量上限

constexpr uint32_t DM_ENABLE_FRAME_DURATION = 10;  // DM电机工作时，每隔多长时间发送一次使能帧 (ms)

#endif  // MOTOR_CONFIG_H

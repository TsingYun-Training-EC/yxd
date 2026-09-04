#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

#include <cstddef>

/*
 * 电机通用配置
 */

#define REPORT_MOTOR_ONLINE_OFFLINE      // 记录电机上线/下线
#define REPORT_MOTOR_UNEXPECTED_OFFLINE  // 记录电机非预期掉线 (电管输出口有供电，但电机不在线)

constexpr size_t GLOBAL_MOTOR_MAX_N = 32;  // 全局电机最大数量

/*
 * DM电机配置
 */

#define ENABLE_DM_MOTOR_AUTO_RECOVER  // 启用DM电机错误状态自动恢复

constexpr size_t DM_MOTOR_MAX_N = 16;  // DM电机数量上限

constexpr uint32_t DM_ENABLE_FRAME_DURATION = 10;  // DM电机工作时，每隔多长时间发送一次使能帧 (ms)

#endif  // MOTOR_CONFIG_H

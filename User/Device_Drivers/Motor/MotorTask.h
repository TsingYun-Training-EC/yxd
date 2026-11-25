#ifndef MOTOR_TASK_H
#define MOTOR_TASK_H

#include <atomic>
#include "Motor_Base.h"
#include "Motor_Config.h"

extern Motor_Base* g_motor_registry[GLOBAL_MOTOR_MAX_N];  // 全局电机注册表
extern std::atomic<size_t> g_motor_count;                 // 全局电机数量

/**
 * @brief 向全局电机注册表添加一个电机
 * @param motor 电机对象指针
 */
void Motor_GlobalRegister(Motor_Base* motor);

void MotorTask_Init();

void MotorTask_Service(uint32_t now_ms);

extern uint32_t g_motor_control_cycle;

#endif  // MOTOR_TASK_H

#ifndef MOTOR_TASK_H
#define MOTOR_TASK_H

#include <atomic>
#include "Motor_Config.h"

using MotorServiceFunc = void(void* context);

struct MotorRegistry
{
    void* context;
    MotorServiceFunc* service_func;
};

extern MotorRegistry g_motor_registry[GLOBAL_MOTOR_MAX_N];
extern std::atomic<size_t> g_motor_count;

void Motor_GlobalRegister(void* context, MotorServiceFunc* service_func);

void MotorTask_Init();

void MotorTask_Service(uint32_t now_ms);

extern uint32_t g_motor_control_cycle;

#endif  // MOTOR_TASK_H

#include "MotorTask.h"

#include <cassert>
#include "DJI_Motor_Driver.h"
#include "DM_Motor_Driver.h"

void Motor_GlobalRegister(Motor_Base* motor)
{
    int i = g_motor_count.fetch_add(1);
    assert(i < GLOBAL_MOTOR_MAX_N);

    g_motor_registry[i] = motor;
}

void MotorTask_Init()
{
    DJI_Motor_Driver::Static_Init();
    DM_Motor_Driver::Static_Init();
}

void MotorTask_Service(uint32_t now_ms)
{
    for (int i = 0; i < g_motor_count.load(); i++)
    {
        g_motor_registry[i]->MotorTask_Service();
    }

    DJI_Motor_Driver::Static_Service();
    DM_Motor_Driver::Static_Service();

    g_motor_control_cycle++;
}

Motor_Base* g_motor_registry[GLOBAL_MOTOR_MAX_N];
std::atomic<size_t> g_motor_count = 0;

uint32_t g_motor_control_cycle;

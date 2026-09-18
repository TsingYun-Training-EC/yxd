#include "ShootFric.h"

#include "Plot.h"

void ShootFric::Init(const ShootFric_Para& para)
{
    this->para = para;

    for (int i = 0; i < SHOOT_FRIC_N; i++)
    {
        auto& fric = para.frics[i];
        Motor_Para_t motor_para = {
            .reverse = fric.reversed,
            .power_type = PowerType::AmmoBooster,
            .control_duration = para.control_duration
        };
        motors[i].Init(fric.driver_para, motor_para, {.speed_pid = para.speed_pid}, fric.name);
        motors[i].target.enable_angle_loop = false;
    }
}

void ShootFric::Service(uint32_t)
{
    command_in.refresh();
    auto command = command_in.getOrDefault({.fric_enabled = false, .fric_speed = 0.0f});

    bool motor_enabled;
    float target_speed;
    if (command.fric_enabled)  // 摩擦轮开启
    {
        motor_enabled = true;
        target_speed = command.fric_speed;

        shutdown_cd = 0;
    }
    else
    {
        if (last_enabled)
            shutdown_cd = para.shutdown_cd / GetTaskPara().period_ms;

        if (shutdown_cd > 0)  // 关闭后一段时间内: PID控制转速减到0
        {
            motor_enabled = true;
            target_speed = 0.0f;

            shutdown_cd--;
        }
        else  // 冷却结束后: 彻底失能电机
        {
            motor_enabled = false;
            target_speed = 0.0f;
        }
    }

    last_enabled = command.fric_enabled;

    for (int i = 0; i < SHOOT_FRIC_N; i++)
    {
        motors[i].SetEnabled(motor_enabled);
        motors[i].target.speed = target_speed;
    }

    auto& plot_motor = motors[0];
    Plot_Set("Fric", {plot_motor.target.speed, plot_motor.feedback.speed, plot_motor.feedback.intensity});
}

bool ShootFric::HealthCheck()
{
    bool ok = true;
    for (int i = 0; i < SHOOT_FRIC_N; i++)
    {
        ok &= motors[i].HealthCheck();
    }
    return ok;
}

TaskPara ShootFric::GetTaskPara() const
{
    return TaskPara{
        .period_ms = para.control_duration,
        .stack_words = 1024,
        .priority = kPriorityControl
    };
}

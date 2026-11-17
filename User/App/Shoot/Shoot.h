#ifndef SHOOT_H
#define SHOOT_H

#include "Shoot_Para.h"
#include "Motor_All.h"
#include "Messaging.h"
#include "Judge_Data.h"
#include "FreqCounter.h"
#include "Task_Para.h"

using ShootLoader_Motor = Motor<DJI_Motor_Driver, PID_Controller>;  // 拨盘电机

/**
 * @brief 发射拨盘控制
 */
class Shoot
{
public:
    Shoot_Para para{};  // 发射参数

    Input<Shoot_Command> shoot_cmd_in{};
    Input<Shoot_JudgeData> shoot_judge_in{};

    Output<Shoot_Feedback> feedback_out{};

private:
    ShootLoader_Motor motor{};

    bool last_working = false;

    ShootState state = ShootState::None;
    float target_angle = 0.0f;

    float current_heat = 0.0f;
    float current_heat_local = 0.0f;

    float heat_limit = 0.0f;
    float heat_cooldown = 0.0f;

    FreqCounter shoot_freq_counter{};

    uint32_t last_shoot_time = 0;
    uint32_t block_start_time = 0;

    bool single_mode_fire_flag = false;

public:
    void Init(const Shoot_Para& para);

    void Service(uint32_t);

    bool HealthCheck();

    static TaskPara GetTaskPara();

private:
    void Service_HeatCalc();

    void Service_FSM();

    void Service_Feedback();

    uint32_t GetShootMinDuration();

    bool IsShootAllowedNow();

    void ShootOneBullet();
};

#endif  // SHOOT_H

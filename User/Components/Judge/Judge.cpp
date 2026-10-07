#include "Judge.h"

#include "JudgeUtil.h"

void Judge::Init()
{
#ifdef JUDGE_NORMAL
    normal.route_name = "NORMAL";
    normal.uart_id = JUDGE_NORMAL_UART_ID;
    normal.use_remote_frame = false;
    normal.Init();
#endif

#ifdef JUDGE_TRANSMISSION
    transmission.route_name = "TRANSMISSION";
    transmission.uart_id = JUDGE_TRANSMISSION_UART_ID;
    transmission.use_remote_frame = true;
    transmission.Init();

    transmission.remote_out.bind(JudgeRx_Remote);
#endif
}

void Judge::Service(uint32_t now_ms)
{
#ifdef JUDGE_NORMAL
    normal.Service(now_ms);
#endif
#ifdef JUDGE_TRANSMISSION
    transmission.Service(now_ms);
#endif

    Service_DataCollect();
}

bool Judge::HealthCheck()
{
    bool ok = true;
#ifdef JUDGE_NORMAL
    ok &= normal.HealthCheck();
#endif
#ifdef JUDGE_TRANSMISSION
    ok &= transmission.HealthCheck();
#endif
    return ok;
}

TaskPara Judge::GetTaskPara()
{
    return {
        .period_ms = 1,
        .stack_words = 2048,
        .priority = kPriorityControl
    };
}

void Judge::Service_DataCollect()
{
    Collect_ShootData();
    Collect_ChassisData();

#ifdef JUDGE_NORMAL
    g_judge_normal_sync_data = UpdateJudgeNormalSyncData();
#endif
}

void Judge::Collect_ShootData()
{
#ifdef JUDGE_NORMAL

    auto shoot_data = JudgeRx<judge::ShootData>().readDirect();
    auto power_heat = JudgeRx<judge::PowerHeatData>().readDirect();
    auto robot_status = JudgeRx<judge::RobotStatus>().readDirect();

    if (!(shoot_data.has_value() && power_heat.has_value() && robot_status.has_value()))
        return;

    bool is_42mm = shoot_data->bullet_type == 2;
    judge_data::shoot.setExpiry(1000);
    judge_data::shoot = {
        .current_heat = (float)(is_42mm ? power_heat->shooter_42mm_barrel_heat : power_heat->shooter_17mm_barrel_heat),
        .heat_limit = (float)robot_status->shooter_barrel_heat_limit,
        .heat_cooldown = (float)robot_status->shooter_barrel_cooling_value, .bullet_speed = shoot_data->initial_speed,
        .shoot_freq_hz = (float)shoot_data->launching_frequency
    };

#endif
}

void Judge::Collect_ChassisData()
{
#ifdef JUDGE_NORMAL

    auto power_heat = JudgeRx<judge::PowerHeatData>().readDirect();
    auto robot_status = JudgeRx<judge::RobotStatus>().readDirect();
    auto buff = JudgeRx<judge::Buff>().readDirect();

    if (!(power_heat.has_value() && robot_status.has_value()))
        return;

    std::optional<float> ratio;
    if (buff.has_value())
    {
        uint8_t energy_byte = buff->remaining_energy;
        if (energy_byte & 1)
            ratio = 1.25f;
        else if (energy_byte & (1 << 1))
            ratio = 1.0f;
        else if (energy_byte & (1 << 2))
            ratio = 0.5f;
        else if (energy_byte & (1 << 3))
            ratio = 0.3f;
        else if (energy_byte & (1 << 4))
            ratio = 0.15f;
        else if (energy_byte & (1 << 5))
            ratio = 0.05f;
        else if (energy_byte & (1 << 6))
            ratio = 0.01f;
        else
            ratio = 0.0f;
    }
    else
    {
        ratio = std::nullopt;
    }

    judge_data::chassis.setExpiry(1000);
    judge_data::chassis = {
        .power_limit = (float)robot_status->chassis_power_limit,
        .buffer_energy = (float)power_heat->buffer_energy,
        .remain_energy_ratio = ratio
    };

#endif
}

Judge Judge::judge{};

namespace judge_data
{
#ifdef JUDGE_NORMAL
    Output<Shoot_JudgeData> shoot{};
    Output<Chassis_JudgeData> chassis{};
#endif
}  // namespace judge_data

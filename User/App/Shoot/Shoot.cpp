#include "Shoot.h"

#include "elog.h"
#include "StopMode.h"
#include "Plot.h"

void Shoot::Init(const Shoot_Para& para)
{
    this->para = para;

    this->para.motor_para.power_type = PowerType::AmmoBooster;

    motor.Init(para.driver_para, this->para.motor_para, para.pid, "Loader");

    shoot_freq_counter.set_expectation(10.0f, 0.1);
}

void Shoot::Service(uint32_t)
{
    shoot_judge_in.refresh();
    shoot_cmd_in.refresh();

    Service_HeatCalc();
    Service_FSM();
    Service_Feedback();

    Plot_Set("Loader", {motor.target.angle, motor.feedback.angle, motor.feedback.intensity});
    Plot_Set("ShootHeat", {current_heat, heat_limit});
}

bool Shoot::HealthCheck()
{
    return motor.HealthCheck();
}

TaskPara Shoot::GetTaskPara()
{
    return {
        .period_ms = 2,
        .stack_words = 1024,
        .priority = kPriorityControl
    };
}

void Shoot::Service_HeatCalc()
{
    // 确定热量上限/冷却速率
    if (shoot_judge_in.available())
    {
        auto& judge_data = *shoot_judge_in;
        heat_limit = judge_data.heat_limit;
        heat_cooldown = judge_data.heat_cooldown;
    }
    else
    {
        heat_limit = para.heat_limit_fallback;
        heat_cooldown = para.heat_cooldown_fallback;
    }

    // 本地热量值冷却
    current_heat_local -= heat_cooldown * GetTaskPara().period_ms / 1000.0f;
    current_heat_local = std::max(current_heat_local, 0.0f);

    if (shoot_judge_in.available())
    {
        auto& judge_data = *shoot_judge_in;

        // 互补滤波: 本地热量(高通), 裁判系统热量(低通)
        current_heat = para.alpha * current_heat_local + (1.0f - para.alpha) * judge_data.current_heat;
        current_heat = std::max(current_heat, shoot_judge_in->current_heat);  // 保底: 估计热量不应小于裁判系统反馈热量
    }
    else
    {
        current_heat = current_heat_local;
    }
}

void Shoot::Service_FSM()
{
    auto cmd = shoot_cmd_in.getOrDefault({.enable = false, .mode = ShootMode::Stop});

    if (cmd.mode != ShootMode::Single)
        single_mode_fire_flag = false;

    if (!motor.Online() || !cmd.enable || StopMode::stop.IsStop())
    {
        state = ShootState::None;

        motor.SetEnabled(false);
        last_working = false;

        return;
    }

    motor.SetEnabled(true);

    if (!last_working)
    {
        state = ShootState::Prepared;
        last_working = true;

        // 开始工作瞬间: 目标角度对齐实际角度
        target_angle = motor.target.angle = motor.feedback.angle;
    }

    if (state == ShootState::Block)
    {
        if (HAL_GetTick() - block_start_time > para.block_revert_time)  // 时间到，卡弹处理结束
        {
            state = ShootState::Shoot;

            // 恢复原目标角度
            motor.target.angle = target_angle;
        }
        else
        {
            return;
        }
    }

    // 电机力矩超限 -> 开始卡弹处理
    float torque_k = std::abs(motor.feedback.torque) / motor.trait.torque_limit;
    if (torque_k > para.block_threshold_k)
    {
        state = ShootState::Block;
        block_start_time = HAL_GetTick();
        elog_warn("Shoot", "Loader block detected, k=%.3f", torque_k);

        // 目标角度 <- 当前角度 - 倒转
        motor.target.angle = motor.feedback.angle - para.block_revert_angle;

        return;
    }

    if (state == ShootState::Shoot)
    {
        // 已转过单个拨齿角度的一定比例 -> 判定已打出一发弹丸，可以继续触发发射
        if (target_angle - motor.feedback.angle <= para.angle_per_bullet * (1.0f - para.shoot_angle_k))
        {
            state = ShootState::Prepared;
        }
    }

    if (state == ShootState::Prepared)
    {
        // 判断开火指令
        bool fire_flag = cmd.mode == ShootMode::Continuous || (cmd.mode == ShootMode::Single && !single_mode_fire_flag);

        if (fire_flag && IsShootAllowedNow())
        {
            state = ShootState::Shoot;
            if (cmd.mode == ShootMode::Single)
                single_mode_fire_flag = true;

            ShootOneBullet();
        }
    }

    motor.target.angle = target_angle;
    motor.target.enable_angle_loop = true;
}

void Shoot::Service_Feedback()
{
    feedback_out.setExpiry(10);
    feedback_out.write({.working = state != ShootState::None, .count = shoot_freq_counter.total_count(), .current_freq = shoot_freq_counter.frequency(), .current_heat = current_heat, .is_blocked = state == ShootState::Block});

    static uint32_t last_log_time = 0;
    uint32_t now_time = HAL_GetTick();
    if (now_time - last_shoot_time <= 2000 && now_time - last_log_time >= 500)
    {
        if (shoot_judge_in.available())
            elog_verbose("Shoot", "Shoot freq=%.1fHz (judge)", shoot_judge_in->shoot_freq_hz);
        else
            elog_verbose("Shoot", "Shoot freq=%.1fHz (local, maybe inaccurate)", shoot_freq_counter.frequency());

        last_log_time = now_time;
    }
}

uint32_t Shoot::GetShootMinDuration()
{
    // 接近热量上限时: 射击间隔在满速与持续射频间插值
    if (current_heat > heat_limit - para.shoot_freq_degrade_range)
    {
        float k = (heat_limit - current_heat) / para.shoot_freq_degrade_range;
        float stable_freq = heat_cooldown / para.heat_per_bullet;
        uint32_t min_duration = std::ceil(para.shoot_min_duration + k * (1000.0f / stable_freq - para.shoot_min_duration));
        min_duration = std::min(min_duration, para.shoot_min_duration);
        return min_duration;
    }
    else
    {
        return para.shoot_min_duration;
    }
}

bool Shoot::IsShootAllowedNow()
{
    // 两次发射间隔不得过短
    if (HAL_GetTick() - last_shoot_time < GetShootMinDuration())
        return false;

    // 不得热量超限
    if (current_heat + para.heat_per_bullet > heat_limit)
        return false;

    return true;
}

void Shoot::ShootOneBullet()
{
    target_angle += para.angle_per_bullet;
    last_shoot_time = HAL_GetTick();

    current_heat_local += para.heat_per_bullet;  // 本地热量累积
    shoot_freq_counter.trigger();                // 频率统计

    elog_verbose("Shoot", "Shoot one bullet, target_angle=%.2f, total=%d", target_angle, (int)shoot_freq_counter.total_count());
}

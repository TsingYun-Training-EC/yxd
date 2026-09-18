#ifndef JUDGE_DATA_H
#define JUDGE_DATA_H

/**
 * @brief 裁判系统发射状态反馈
 */
struct Shoot_JudgeData
{
    float current_heat;  // 当前热量

    float heat_limit;     // 热量上限
    float heat_cooldown;  // 每秒热量冷却

    uint32_t projectile_allowance;  // 允许发弹量

    float bullet_speed;  // 当前弹速
};

#endif  // JUDGE_DATA_H

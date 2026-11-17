#ifndef SHOOT_PARA_H
#define SHOOT_PARA_H

#include "Motor_Para.h"

using Loader_DriverPara = DJI_Motor_Para_t;  // 拨盘驱动参数类型

using Fric_DriverPara = DJI_Motor_Para_t;  // 摩擦轮驱动参数类型

constexpr size_t SHOOT_FRIC_N = 2;  // 摩擦轮数量

/**
 * @brief 发射参数
 */
struct Shoot_Para
{
    Loader_DriverPara driver_para{};  // 拨盘电机驱动参数
    Motor_Para_t motor_para{};        // 拨盘电机参数

    PID_Controller_Para_t pid{};  // 拨盘PID参数 (双环)

    float angle_per_bullet = 45.0f;  // 打出一发弹丸，拨盘需转动的角度 (deg)
    float shoot_angle_k = 0.5f;      // 转动角度超过(k*单个拨齿角度)时，判定已打出一发弹丸

    float block_threshold_k = 0.8f;    // 卡弹阈值 (当前力矩 / 电机力矩上限)
    float block_revert_angle = 2.0f;   // 卡弹倒转角度 (deg)
    uint32_t block_revert_time = 100;  // 卡弹倒转时间 (ms)

    float heat_per_bullet = 10.0f;         // 每发弹丸增加的热量
    float heat_limit_fallback = 260.0f;    // 热量上限fallback (裁判系统数据不可用时)
    float heat_cooldown_fallback = 30.0f;  // 每秒热量冷却fallback (裁判系统数据不可用时)

    float alpha = 0.95f;  // 高低通互补滤波权重 (本地热量/裁判系统热量)

    uint32_t shoot_min_duration = 50;     // 最小发射间隔时间 (ms)
    float shoot_freq_degrade_range = 50;  // (热量上限-当前热量)小于该值时，开始逐渐降低弹频
};

/**
 * @brief 发射模式
 */
enum class ShootMode
{
    Stop = 0,       // 停止
    Single = 1,     // 单发 (需要指令切回Stop再切回Single，才能打出下一发)
    Continuous = 2  // 连发
};

enum class ShootState
{
    None = 0,
    Shoot = 1,
    Prepared = 2,
    Block = 3
};

/**
 * @brief 发射控制指令
 */
struct Shoot_Command
{
    bool enable = false;               // 是否使能发射 (false时拨盘无力)
    ShootMode mode = ShootMode::Stop;  // 发射模式
};

/**
 * @brief 发射反馈
 */
struct Shoot_Feedback
{
    bool working;  // 拨盘电机是否在线

    uint32_t count;  // 累计打出的弹丸数

    float current_freq;  // 当前射频 (Hz)
    float current_heat;  // 当前热量

    bool is_blocked;  // 是否处于卡弹处理状态
};

/**
 * @brief 单个摩擦轮电机的参数
 */
struct SingleFric_Para
{
    Fric_DriverPara driver_para{};  // 电机驱动参数
    bool reversed = false;          // 是否反转方向
    const char* name = nullptr;     // 电机名称
};

/**
 * @brief 摩擦轮参数
 */
struct ShootFric_Para
{
    SingleFric_Para frics[SHOOT_FRIC_N]{};  // 各摩擦轮电机参数
    PID_Para_t speed_pid{};                 // PID速度环参数

    uint32_t control_duration = 2;  // 控制周期

    uint32_t shutdown_cd = 1000;  // 关闭冷却时间 (ms)
};

/**
 * @brief 摩擦轮控制指令
 */
struct ShootFric_Command
{
    bool fric_enabled = false;  // 是否开摩擦轮
    float fric_speed = 100.0f;  // 目标转速 (rpm)
};

#endif  // SHOOT_PARA_H

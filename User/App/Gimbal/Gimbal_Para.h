#ifndef GIMBAL_YAW_PARA_H
#define GIMBAL_YAW_PARA_H

#include "Motor_Para.h"

using YawMotor_DriverPara = DJI_Motor_Para_t;  // yaw电机驱动参数 (请根据实际修改)

using PitchMotor_DriverPara = DM_Motor_Para_t;  // pitch电机驱动参数 (请根据实际修改)

/**
 * @brief yaw轴参数
 */
struct GimbalYaw_Para
{
    YawMotor_DriverPara driver_para{};  // 电机驱动参数
    Motor_Para_t motor_para{};          // 电机基本参数 (请标定正方向(向左转头)、零点)

    SMC_Para_t smc_para{};  // SMC控制参数

    float yaw_rotational_inertia = 0.0f;  // 云台关于yaw轴的转动惯量 (kg·m²)
};

/**
 * @brief pitch轴参数
 */
struct GimbalPitch_Para
{
    PitchMotor_DriverPara driver_para{};  // 电机驱动参数
    Motor_Para_t motor_para{};            // 电机基本参数 (请标定正方向(抬头)、零点、软件限位)

    PID_Controller_Para_t pid_para{};  // PID控制参数

    float pitch_rotational_inertia = 0.0f;     // 云台关于pitch轴的转动惯量 (kg·m²)
    float gravity_compensation_torque = 0.0f;  // pitch重力补偿力矩 (N·m, pitch水平时能让云台平衡的力矩)
};

/**
 * @brief 云台控制目标
 */
struct GimbalTarget
{
    float angle = 0.0f;  // 目标角度 (deg)
    float speed = 0.0f;  // 速度前馈 (deg/s)
    float acc = 0.0f;    // 加速度前馈 (deg/s²)
};

/**
 * @brief 云台状态反馈
 */
struct GimbalFeedback
{
    float angle = 0.0f;  // 当前角度
    float speed = 0.0f;  // 当前速度
};

#endif  // GIMBAL_YAW_PARA_H

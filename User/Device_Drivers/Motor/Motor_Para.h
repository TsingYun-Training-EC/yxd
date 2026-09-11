#ifndef MOTOR_PARA_H
#define MOTOR_PARA_H

#include <cstdint>
#include "PID_Para.h"
#include "CAN_Para.h"
#include "Driver_math.h"
#include "Judge_Para.h"
#include "SMC_Para.h"

#pragma region Motor Universal Parameters

/**
 * @brief 电机特性参数
 * @details 电机的固有参数，特定于电机型号
 */
struct Motor_Trait_t
{
    const char* name = nullptr;  // 电机型号名称

    /**
     * @brief 输出力矩(N·m) 与 intensity(原始输出值) 的比值
     * @details intensity * torque_const == 输出力矩(N·m)
     */
    float torque_const;

    float intensity_limit;  // 最大intensity (原始输出值)
    float torque_limit;     // 最大输出力矩 (N·m)

    float raw_encoder_angle_min;  // 编码器多圈角度下限 (deg)
    float raw_encoder_angle_max;  // 编码器多圈角度上限 (deg)
};

/**
 * @brief 电机基本参数
 */
struct Motor_Para_t
{
    bool reverse = false;           // 是否反转电机方向
    float encoder_zero_pos = 0.0f;  // 编码器零点 (deg, 0~360, 减速前)
    float reduction_rate = 1.0f;    // 减速比

    bool use_ext_speed_feedback = false;  // 是否使用外部速度反馈
    bool use_ext_angle_feedback = false;  // 是否使用外部角度反馈

    bool use_angle_limit = false;  // 是否启用软件限位
    float angle_limit_min = 0.0f;  // 限位角度下限 (deg, 对应编码器角度, [-360, 360])
    float angle_limit_max = 0.0f;  // 限位角度上限 (deg, 对应编码器角度, [-360, 360])

    PowerType power_type = PowerType::Chassis;  // 电源类型

    uint32_t control_duration = 1;  // 控制周期 (ms)
};

#pragma endregion

#pragma region Motor Driver Parameters

/**
 * @brief DJI电机型号
 */
enum class DJI_Motor_Type
{
    None = 0,              // (无效值)
    DJI_3508 = 1,          // DJI3508
    DJI_6020 = 2,          // DJI6020 (电压控制)
    DJI_2006 = 3,          // DJI2006
    DJI_6020_Current = 4,  // DJI6020 (电流控制)
};

/**
 * @brief DJI电机驱动参数
 */
struct DJI_Motor_Para_t
{
    DJI_Motor_Type motor_type = DJI_Motor_Type::None;  // 电机型号
    CanType_e can_type = CAN_TYPE_1;                   // CAN总线编号
    uint32_t motor_id = 0;                             // 电机/电调ID (1~8)
};

/**
 * @brief DM电机驱动参数
 */
struct DM_Motor_Para_t
{
    CanType_e can_type = CAN_TYPE_1;  // CAN总线编号
    uint32_t can_id = 0;              // CAN ID (见 DMTool-参数设置-通讯参数)
    uint32_t master_id = 0;           // Master ID (见 DMTool-参数设置-通讯参数)

    float PMAX = 12.5664f;  // PMAX (见 DMTool-参数设置-控制幅值)
    float VMAX = 30.0f;     // VMAX (见 DMTool-参数设置-控制幅值)
    float TMAX = 10.0f;     // TMAX (见 DMTool-参数设置-控制幅值)
};

#pragma endregion

#pragma region Controller Parameters

/**
 * @brief PID控制参数
 */
struct PID_Controller_Para_t
{
    PID_Para_t speed_pid{};  // 速度环PID参数
    PID_Para_t angle_pid{};  // 角度环PID参数
};

/**
 * @brief MIT控制参数
 * @attention 该参数的单位与达妙MIT参数单位不同
 * @attention 若要迁移达妙的MIT参数，请用 MIT_Para_From_DM(dm_kp, dm_kd)
 */
struct MIT_Controller_Para_t
{
    float kp = 0.0f;  // KP (N·m/deg)
    float kd = 0.0f;  // KD (N·m/rpm)

    /**
     * @brief MIT控制参数 (兼容达妙格式)
     * @param dm_kp KP (N·m/rad)
     * @param dm_kd KD (N·m/(rad/s))
     * @return 标准MIT参数
     */
    static constexpr MIT_Controller_Para_t From_DM(float dm_kp, float dm_kd)
    {
        return {
            .kp = dm_kp * (2.0f * PI) / 360.0f,
            .kd = dm_kd * (2.0f * PI) / 60.0f
        };
    }
};

/**
 * @brief MIT控制参数 (兼容达妙格式)
 * @param dm_kp KP (N·m/rad)
 * @param dm_kd KD (N·m/(rad/s))
 * @return 标准MIT参数
 */
#define MIT_Para_From_DM MIT_Controller_Para_t::From_DM

/**
 * @brief 纯力矩控制参数 (空结构体，仅用作占位)
 */
struct Torque_Controller_Para_t
{
};

/**
 * @brief 电机滑模控制器参数
 */
using SMC_Controller_Para_t = SMC_Para_t;

#pragma endregion

#pragma region Filtering Parameters

/**
 * @brief 空滤波器参数 (空结构体，仅用作占位)
 */
struct None_Filter_Para_t
{
};

/**
 * @brief 一阶滤波器参数
 */
struct FirstOrder_Filter_Para_t
{
    float alpha_speed = 1.0f;
    float alpha_angle = 1.0f;
};

#pragma endregion

#endif  // MOTOR_PARA_H

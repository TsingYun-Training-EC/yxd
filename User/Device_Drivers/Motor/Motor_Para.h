#ifndef MOTOR_PARA_H
#define MOTOR_PARA_H

#include <cstdint>
#include "PID_Para.h"
#include "CAN_Para.h"

/**
 * @brief DJI 电机类型
 */
typedef enum
{
    DJI_3508 = 0,
    DJI_2006,
    DJI_6020,
} MotorType_e;

/**
 * @brief DJI 电机参数
 */
struct Motor_Para_t
{
    /**** 电机通信设置 ****/
    uint16_t motor_id = 0;            // 电机逻辑ID (范围1~8，不是CAN ID)
    CanType_e can_type = CAN_TYPE_1;  // 所在总线

    /**** 电机自身参数设置 ****/
    MotorType_e motor_type = DJI_3508;  // 电机型号
    float reductionRate = 0.0f;         // 减速比 (设为0则根据电机型号自动填写)
    float torqueConst = 0.0f;           // 扭矩缩放系数，单位：N·m / raw_current_lsb (设为0则根据电机型号自动填写)
    bool reverse_direction = false;     // 软件层面将电机反向

    /**** 控制模式设置 ****/
    bool enable_speedloop = true;         // 使能速度环
    bool enable_angleloop = true;         // 使能角度环
    bool use_ext_speed_feedback = false;  // 是否使用外部速度反馈
    bool use_ext_angle_feedback = false;  // 是否使用外部角度反馈

    /**** 控制参数设置 ****/
    PID_Para_t speed_pid{};  // 速度环PID参数
    PID_Para_t angle_pid{};  // 角度环PID参数 (若不使用则忽略)
};

#endif  // MOTOR_PARA_H

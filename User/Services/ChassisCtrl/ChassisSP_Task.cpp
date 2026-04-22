#include "ChassisSP_Task.h"

#include <math.h>
#include <string.h>

#include "board_params.h"
#include "chassis_params.h"

namespace
{
    constexpr float kSqrtHalf = 0.70710678118f;
    constexpr float kChassisRotateRadius =
        (CHASSIS_WHEEL_TRACK + CHASSIS_WHEEL_BASE) * 0.5f;

    static CanType_e ToCanType(uint8_t channel)
    {
        switch (channel)
        {
            case 1U:
                return CAN_TYPE_1;
            case 2U:
                return CAN_TYPE_2;
            case 3U:
                return CAN_TYPE_3;
            default:
                return CAN_TYPE_1;
        }
    }
}  // namespace

Chassis_SP Chassis_SP::chassis_sp;

Chassis_SP::Chassis_SP()
{
    memset(&can_fl_, 0, sizeof(can_fl_));
    memset(&can_fr_, 0, sizeof(can_fr_));
    memset(&can_bl_, 0, sizeof(can_bl_));
    memset(&can_br_, 0, sizeof(can_br_));

    mode_ = CHASSIS_MODE_STOP;

    target_vx_ = 0.0f;
    target_vy_ = 0.0f;
    target_wz_ = 0.0f;

    actual_vx_ = 0.0f;
    actual_vy_ = 0.0f;
    actual_wz_ = 0.0f;

    yaw_error_deg_ = 0.0f;
}

void Chassis_SP::Init()
{
    motor_fl_.Init(DJI_3508, FL_MOTOR_ID, CHASSIS_MOTOR_PID_KP, CHASSIS_MOTOR_PID_KI, CHASSIS_MOTOR_PID_KD, 0.0f, 0.0f, 0.0f);

    motor_fr_.Init(DJI_3508, FR_MOTOR_ID, CHASSIS_MOTOR_PID_KP, CHASSIS_MOTOR_PID_KI, CHASSIS_MOTOR_PID_KD, 0.0f, 0.0f, 0.0f);

    motor_bl_.Init(DJI_3508, BL_MOTOR_ID, CHASSIS_MOTOR_PID_KP, CHASSIS_MOTOR_PID_KI, CHASSIS_MOTOR_PID_KD, 0.0f, 0.0f, 0.0f);

    motor_br_.Init(DJI_3508, BR_MOTOR_ID, CHASSIS_MOTOR_PID_KP, CHASSIS_MOTOR_PID_KI, CHASSIS_MOTOR_PID_KD, 0.0f, 0.0f, 0.0f);
}

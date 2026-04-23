#include "ChassisSP_Task.h"

#include <math.h>
#include <string.h>

#include "board_params.h"
#include "chassis_params.h"
#include "monitor_params.h"

/**
 * @file ChassisSP_Task.cpp
 * @brief Implementation of four-wheel chassis speed controller.
 * @details
 * This module converts target chassis velocity to wheel motor rpm commands,
 * applies follow/spin mode logic, and sends grouped DJI CAN commands.
 */

namespace
{
    constexpr float kSqrtHalf = 0.70710678118f;
    constexpr float kDegToRad = 0.01745329252f;
    constexpr uint32_t kDjiCmdIdLow = 0x200U;
    constexpr uint32_t kDjiCmdIdHigh = 0x1FFU;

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

    static float Clamp(float value, float min_value, float max_value)
    {
        if (value < min_value)
        {
            return min_value;
        }
        if (value > max_value)
        {
            return max_value;
        }
        return value;
    }

    static float NormalizeDeg180(float deg)
    {
        while (deg > 180.0f)
        {
            deg -= 360.0f;
        }

        while (deg < -180.0f)
        {
            deg += 360.0f;
        }

        return deg;
    }
}  // namespace

Chassis_SP Chassis_SP::chassis_sp;

/**
 * @brief Construct object and clear runtime states.
 */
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

    command_vx_ = 0.0f;
    command_vy_ = 0.0f;
    command_wz_ = 0.0f;

    actual_vx_ = 0.0f;
    actual_vy_ = 0.0f;
    actual_wz_ = 0.0f;

    yaw_error_deg_ = 0.0f;
    filtered_yaw_error_deg_ = 0.0f;
}

/**
 * @brief Initialize motor loops, follow PID and CAN device registration.
 */
void Chassis_SP::Init()
{
    motor_fl_.Init(DJI_3508, FL_MOTOR_ID, CHASSIS_MOTOR_PID_KP, CHASSIS_MOTOR_PID_KI, CHASSIS_MOTOR_PID_KD, 0.0f, 0.0f, 0.0f);
    motor_fr_.Init(DJI_3508, FR_MOTOR_ID, CHASSIS_MOTOR_PID_KP, CHASSIS_MOTOR_PID_KI, CHASSIS_MOTOR_PID_KD, 0.0f, 0.0f, 0.0f);
    motor_bl_.Init(DJI_3508, BL_MOTOR_ID, CHASSIS_MOTOR_PID_KP, CHASSIS_MOTOR_PID_KI, CHASSIS_MOTOR_PID_KD, 0.0f, 0.0f, 0.0f);
    motor_br_.Init(DJI_3508, BR_MOTOR_ID, CHASSIS_MOTOR_PID_KP, CHASSIS_MOTOR_PID_KI, CHASSIS_MOTOR_PID_KD, 0.0f, 0.0f, 0.0f);

    motor_fl_.EnablePositionLoop(0U);
    motor_fr_.EnablePositionLoop(0U);
    motor_bl_.EnablePositionLoop(0U);
    motor_br_.EnablePositionLoop(0U);

    {
        const float max_follow_wz = MAX_MOTOR_RPM / (CHASSIS_MOTOR_SPEED_K * kChassisRotateRadius);

        yaw_follow_pid_.Init(YAW_FOLLOW_KP, YAW_FOLLOW_KI, YAW_FOLLOW_KD, 0.0f, max_follow_wz, max_follow_wz, 0.001f, 0.0f, 0.0f, 0.0f, 0.0f, PID_D_First_DISABLE);
        yaw_follow_pid_.Set_Target(0.0f);
        yaw_follow_pid_.Set_Integral_Error(0.0f);
    }

    RegisterMotorCanDevices();
    Stop();
}

/**
 * @brief Update chassis mode and reset related states when needed.
 * @param mode Target control mode.
 */
void Chassis_SP::SetMode(Chassis_Mode_e mode)
{
    if (mode_ == mode)
    {
        return;
    }

    if (mode == CHASSIS_MODE_FOLLOW)
    {
        yaw_follow_pid_.Set_Target(0.0f);
        yaw_follow_pid_.Set_Integral_Error(0.0f);
        filtered_yaw_error_deg_ = 0.0f;
    }

    if (mode == CHASSIS_MODE_STOP)
    {
        target_vx_ = 0.0f;
        target_vy_ = 0.0f;
        target_wz_ = 0.0f;
    }

    mode_ = mode;
}

/**
 * @brief Set full target velocity command.
 * @param vx Translation velocity x, unit: m/s.
 * @param vy Translation velocity y, unit: m/s.
 * @param wz Rotation velocity z, unit: rad/s.
 */
void Chassis_SP::SetTargetVelocity(float vx, float vy, float wz)
{
    target_vx_ = vx;
    target_vy_ = vy;
    target_wz_ = wz;
}

/**
 * @brief Set translation velocity command only.
 * @param vx Translation velocity x, unit: m/s.
 * @param vy Translation velocity y, unit: m/s.
 */
void Chassis_SP::SetTargetVelocity(float vx, float vy)
{
    target_vx_ = vx;
    target_vy_ = vy;
}

/**
 * @brief Set rotation velocity command only.
 * @param wz Rotation velocity z, unit: rad/s.
 */
void Chassis_SP::SetTargetRotateVelocity(float wz)
{
    target_wz_ = wz;
}

/**
 * @brief Update yaw error input for follow/spin solver.
 * @param yaw_error_deg Yaw error in degree.
 */
void Chassis_SP::SetYawErrorDeg(float yaw_error_deg)
{
    yaw_error_deg_ = NormalizeDeg180(yaw_error_deg);
}

/**
 * @brief Force stop state and clear control-related states.
 */
void Chassis_SP::Stop()
{
    target_vx_ = 0.0f;
    target_vy_ = 0.0f;
    target_wz_ = 0.0f;

    command_vx_ = 0.0f;
    command_vy_ = 0.0f;
    command_wz_ = 0.0f;

    yaw_follow_pid_.Set_Target(0.0f);
    yaw_follow_pid_.Set_Integral_Error(0.0f);
    filtered_yaw_error_deg_ = 0.0f;

    mode_ = CHASSIS_MODE_STOP;
}

/**
 * @brief Handle one motor feedback frame.
 * @param device Pointer to Motor_DJI instance.
 * @param frame CAN frame data.
 */
void Chassis_SP::MotorRxCallback(void* device, const CAN_Frame_t* frame)
{
    if ((device == nullptr) || (frame == nullptr))
    {
        return;
    }

    Motor_DJI* motor = static_cast<Motor_DJI*>(device);
    motor->RxFromCAN((uint8_t*)frame->data);
}

/**
 * @brief Offline callback to zero the motor output.
 * @param device Pointer to Motor_DJI instance.
 */
void Chassis_SP::MotorOfflineCallback(void* device)
{
    if (device == nullptr)
    {
        return;
    }

    Motor_DJI* motor = static_cast<Motor_DJI*>(device);
    motor->targetSpeed = 0.0f;
    motor->Setzeroputput();
}

/**
 * @brief Register four chassis motors in CAN device manager.
 */
void Chassis_SP::RegisterMotorCanDevices()
{
    // 记得重点关注一下底盘电机每个走哪路can,这里默认都走同一路can了,如果更改,可以自行更改参数
    const CanType_e motor_bus = ToCanType(CAN_BUS_CHASSIS_MOTOR_CHANNEL);

    memset(&can_fl_, 0, sizeof(can_fl_));
    can_fl_.bus = motor_bus;
    can_fl_.rx_id = 0x200U + FL_MOTOR_ID;
    can_fl_.tx_id = (FL_MOTOR_ID <= 4U) ? kDjiCmdIdLow : kDjiCmdIdHigh;
    can_fl_.is_ext = 0U;
    can_fl_.device_ptr = &motor_fl_;
    can_fl_.rx_callback = MotorRxCallback;
    can_fl_.offline_callback = MotorOfflineCallback;
    can_fl_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;
    CAN_RegisterDevice(&can_fl_);

    memset(&can_fr_, 0, sizeof(can_fr_));
    can_fr_.bus = motor_bus;
    can_fr_.rx_id = 0x200U + FR_MOTOR_ID;
    can_fl_.tx_id = (FL_MOTOR_ID <= 4U) ? kDjiCmdIdLow : kDjiCmdIdHigh;
    can_fr_.is_ext = 0U;
    can_fr_.device_ptr = &motor_fr_;
    can_fr_.rx_callback = MotorRxCallback;
    can_fr_.offline_callback = MotorOfflineCallback;
    can_fr_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;
    CAN_RegisterDevice(&can_fr_);

    memset(&can_bl_, 0, sizeof(can_bl_));
    can_bl_.bus = motor_bus;
    can_bl_.rx_id = 0x200U + BL_MOTOR_ID;
    can_fl_.tx_id = (FL_MOTOR_ID <= 4U) ? kDjiCmdIdLow : kDjiCmdIdHigh;
    can_bl_.is_ext = 0U;
    can_bl_.device_ptr = &motor_bl_;
    can_bl_.rx_callback = MotorRxCallback;
    can_bl_.offline_callback = MotorOfflineCallback;
    can_bl_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;
    CAN_RegisterDevice(&can_bl_);

    memset(&can_br_, 0, sizeof(can_br_));
    can_br_.bus = motor_bus;
    can_br_.rx_id = 0x200U + BR_MOTOR_ID;
    can_fl_.tx_id = (FL_MOTOR_ID <= 4U) ? kDjiCmdIdLow : kDjiCmdIdHigh;
    can_br_.is_ext = 0U;
    can_br_.device_ptr = &motor_br_;
    can_br_.rx_callback = MotorRxCallback;
    can_br_.offline_callback = MotorOfflineCallback;
    can_br_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;
    CAN_RegisterDevice(&can_br_);
}

/**
 * @brief Solve follow mode command.
 * @details
 * Uses yaw error LPF + yaw PID output for rotation, while rotating
 * translation command from upper frame to chassis command frame.
 */
void Chassis_SP::ComputeFollowMode()
{
    const float yaw_err_deg = NormalizeDeg180(yaw_error_deg_);
    const float yaw_err_rad = yaw_err_deg * kDegToRad;
    const float cos_theta = cosf(yaw_err_rad);
    const float sin_theta = sinf(yaw_err_rad);

    filtered_yaw_error_deg_ =
        (1.0f - CHASSIS_YAW_ERROR_FILTER_ALPHA) * filtered_yaw_error_deg_ +
        CHASSIS_YAW_ERROR_FILTER_ALPHA * yaw_err_deg;

    yaw_follow_pid_.Set_Target(0.0f);
    yaw_follow_pid_.Set_Now(filtered_yaw_error_deg_);
    yaw_follow_pid_.TIM_Adjust_PeriodElapsedCallback();

    command_vx_ = cos_theta * target_vx_ - sin_theta * target_vy_;
    command_vy_ = sin_theta * target_vx_ + cos_theta * target_vy_;
    command_wz_ = -yaw_follow_pid_.Get_Out();
}

/**
 * @brief Solve spin mode command.
 * @details
 * Keeps translation command available and applies explicit target wz.
 * If target wz is near zero, falls back to configured default spin speed.
 */
void Chassis_SP::ComputeSpinMode()
{
    const float yaw_err_deg = NormalizeDeg180(yaw_error_deg_);
    const float yaw_err_rad = yaw_err_deg * kDegToRad;
    const float cos_theta = cosf(yaw_err_rad);
    const float sin_theta = sinf(yaw_err_rad);

    command_vx_ = cos_theta * target_vx_ - sin_theta * target_vy_;
    command_vy_ = sin_theta * target_vx_ + cos_theta * target_vy_;

    if (fabsf(target_wz_) > 0.001f)
    {
        command_wz_ = target_wz_;
    }
    else
    {
        command_wz_ = CHASSIS_REMOTE_SPIN_SPEED;
    }
}

/**
 * @brief Limit translation speed magnitude.
 */
void Chassis_SP::LimitTranslationSpeed()
{
    const float max_speed = CHASSIS_MAX_SPEED * CHASSIS_SPEED_K;
    const float trans_speed = sqrtf(command_vx_ * command_vx_ + command_vy_ * command_vy_);

    if ((trans_speed > max_speed) && (trans_speed > 1e-6f))
    {
        const float scale = max_speed / trans_speed;
        command_vx_ *= scale;
        command_vy_ *= scale;
    }
}

/**
 * @brief Limit rotation speed according to remaining motor rpm budget.
 */
void Chassis_SP::LimitRotationSpeed()
{
    float trans_rpm = 0.0f;
    float rot_rpm = 0.0f;

#if defined(MECANUM_CHASSIS) || defined(MECHANUM_CHASSIS)
    trans_rpm = (fabsf(command_vx_) + fabsf(command_vy_)) * CHASSIS_MOTOR_SPEED_K;
#endif

#ifdef OMNI_DIRECTIONAL_CHASSIS
    trans_rpm = (fabsf(command_vx_) + fabsf(command_vy_)) * kSqrtHalf * CHASSIS_MOTOR_SPEED_K;
#endif
    rot_rpm = fabsf(command_wz_ * kChassisRotateRadius * CHASSIS_MOTOR_SPEED_K);

    if ((trans_rpm + rot_rpm) > MAX_MOTOR_RPM)
    {
        float allowed_rot_rpm = MAX_MOTOR_RPM - trans_rpm;
        if (allowed_rot_rpm < 0.0f)
        {
            allowed_rot_rpm = 0.0f;
        }

        if (rot_rpm > 1e-6f)
        {
            const float scale = allowed_rot_rpm / rot_rpm;
            command_wz_ *= scale;
        }
        else
        {
            command_wz_ = 0.0f;
        }
    }
}

/**
 * @brief Convert chassis command to wheel speed targets and estimate actual speed.
 */
void Chassis_SP::DecodeWheelSpeed()
{
#ifdef MECANUM_CHASSIS
    motor_fl_.targetSpeed =
        (command_vx_ + command_vy_ + command_wz_ * kChassisRotateRadius) *
        CHASSIS_MOTOR_SPEED_K;
    motor_fr_.targetSpeed =
        (-command_vx_ + command_vy_ + command_wz_ * kChassisRotateRadius) *
        CHASSIS_MOTOR_SPEED_K;
    motor_bl_.targetSpeed =
        (command_vx_ - command_vy_ + command_wz_ * kChassisRotateRadius) *
        CHASSIS_MOTOR_SPEED_K;
    motor_br_.targetSpeed =
        (-command_vx_ - command_vy_ + command_wz_ * kChassisRotateRadius) *
        CHASSIS_MOTOR_SPEED_K;
#endif

#ifdef OMNI_DIRECTIONAL_CHASSIS
    motor_fl_.targetSpeed =
        ((command_vx_ - command_vy_) * kSqrtHalf +
         command_wz_ * kChassisRotateRadius) *
        CHASSIS_MOTOR_SPEED_K;
    motor_fr_.targetSpeed =
        ((-command_vx_ - command_vy_) * kSqrtHalf +
         command_wz_ * kChassisRotateRadius) *
        CHASSIS_MOTOR_SPEED_K;
    motor_bl_.targetSpeed =
        ((command_vx_ + command_vy_) * kSqrtHalf +
         command_wz_ * kChassisRotateRadius) *
        CHASSIS_MOTOR_SPEED_K;
    motor_br_.targetSpeed =
        ((-command_vx_ + command_vy_) * kSqrtHalf +
         command_wz_ * kChassisRotateRadius) *
        CHASSIS_MOTOR_SPEED_K;
#endif

    motor_fl_.targetSpeed = Clamp(motor_fl_.targetSpeed, -MAX_MOTOR_RPM, MAX_MOTOR_RPM);
    motor_fr_.targetSpeed = Clamp(motor_fr_.targetSpeed, -MAX_MOTOR_RPM, MAX_MOTOR_RPM);
    motor_bl_.targetSpeed = Clamp(motor_bl_.targetSpeed, -MAX_MOTOR_RPM, MAX_MOTOR_RPM);
    motor_br_.targetSpeed = Clamp(motor_br_.targetSpeed, -MAX_MOTOR_RPM, MAX_MOTOR_RPM);

#ifdef OMNI_DIRECTIONAL_CHASSIS
    {
        const float fl = motor_fl_.realSpeed / CHASSIS_MOTOR_SPEED_K;
        const float fr = motor_fr_.realSpeed / CHASSIS_MOTOR_SPEED_K;
        const float bl = motor_bl_.realSpeed / CHASSIS_MOTOR_SPEED_K;
        const float br = motor_br_.realSpeed / CHASSIS_MOTOR_SPEED_K;

        actual_vx_ = (fl - fr + bl - br) / (4.0f * kSqrtHalf);
        actual_vy_ = (-fl - fr + bl + br) / (4.0f * kSqrtHalf);
        actual_wz_ = (fl + fr + bl + br) / (4.0f * kChassisRotateRadius);
    }
#endif

#ifdef MECANUM_CHASSIS
    {
        const float fl = motor_fl_.realSpeed / CHASSIS_MOTOR_SPEED_K;
        const float fr = motor_fr_.realSpeed / CHASSIS_MOTOR_SPEED_K;
        const float bl = motor_bl_.realSpeed / CHASSIS_MOTOR_SPEED_K;
        const float br = motor_br_.realSpeed / CHASSIS_MOTOR_SPEED_K;

        actual_vx_ = (fl - fr + bl - br) * 0.25f;
        actual_vy_ = (fl + fr - bl - br) * 0.25f;
        actual_wz_ = (fl + fr + bl + br) / (4.0f * kChassisRotateRadius);
    }
#endif
}

/**
 * @brief Update all wheel motor internal loops.
 */
void Chassis_SP::UpdateMotors()
{
    motor_fl_.Handle();
    motor_fr_.Handle();
    motor_bl_.Handle();
    motor_br_.Handle();
}

/**
 * @brief Clear command and force wheel output to zero.
 */
void Chassis_SP::ClearMotorCommand()
{
    command_vx_ = 0.0f;
    command_vy_ = 0.0f;
    command_wz_ = 0.0f;

    actual_vx_ = 0.0f;
    actual_vy_ = 0.0f;
    actual_wz_ = 0.0f;

    motor_fl_.targetSpeed = 0.0f;
    motor_fr_.targetSpeed = 0.0f;
    motor_bl_.targetSpeed = 0.0f;
    motor_br_.targetSpeed = 0.0f;

    motor_fl_.Setzeroputput();
    motor_fr_.Setzeroputput();
    motor_bl_.Setzeroputput();
    motor_br_.Setzeroputput();
}

/**
 * @brief Send grouped DJI motor command frames on configured CAN bus.
 */
void Chassis_SP::SendMotorCommand()
{
    const CanType_e motor_bus = ToCanType(CAN_BUS_CHASSIS_MOTOR_CHANNEL);

    uint8_t tx_low[8] = {0};
    uint8_t tx_high[8] = {0};

    uint8_t has_low = 0U;
    uint8_t has_high = 0U;

    auto pack_motor = [&](Motor_DJI& motor)
    {
        if ((motor.CAN_ID >= 1U) && (motor.CAN_ID <= 4U))
        {
            motor.PackData(tx_low);
            has_low = 1U;
        }
        else if ((motor.CAN_ID >= 5U) && (motor.CAN_ID <= 8U))
        {
            motor.PackData(tx_high);
            has_high = 1U;
        }
    };

    pack_motor(motor_fl_);
    pack_motor(motor_fr_);
    pack_motor(motor_bl_);
    pack_motor(motor_br_);

    if (has_low)
    {
        CAN_SendFrame(motor_bus, kDjiCmdIdLow, 0U, tx_low, 8U);
    }
    if (has_high)
    {
        CAN_SendFrame(motor_bus, kDjiCmdIdHigh, 0U, tx_high, 8U);
    }
}

/**
 * @brief Execute one full chassis control cycle based on current mode.
 */
void Chassis_SP::Service()
{
    switch (mode_)
    {
        case CHASSIS_MODE_STOP:
            ClearMotorCommand();
            SendMotorCommand();
            break;
        case CHASSIS_MODE_FOLLOW:
            ComputeFollowMode();
            break;
        case CHASSIS_MODE_SPIN:
            ComputeSpinMode();
            break;
        case CHASSIS_MODE_DEBUG:
            command_vx_ = target_vx_;
            command_vy_ = target_vy_;
            command_wz_ = target_wz_;
            break;
        default:
            ClearMotorCommand();
            SendMotorCommand();
            return;
    }

    LimitTranslationSpeed();
    LimitRotationSpeed();
    DecodeWheelSpeed();
    UpdateMotors();
    SendMotorCommand();
}

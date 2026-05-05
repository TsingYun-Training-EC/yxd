#include "ChassisSP_Task.h"

#include <math.h>
#include <string.h>

#include "board_params.h"
#include "chassis_params.h"
#include "Driver_math.h"
#include "monitor_params.h"

/**
 * @file ChassisSP_Task.cpp
 * @brief 四轮底盘速度控制器实现。
 * @details
 * 本模块将底盘目标速度转换为轮电机转速指令，
 * 执行跟随/陀螺模式逻辑，并按分组发送 DJI CAN 控制帧。
 */

namespace
{
    constexpr float kSqrtHalf = 0.70710678118f;

    constexpr float kChassisRotateRadius =
        (CHASSIS_WHEEL_TRACK + CHASSIS_WHEEL_BASE) * 0.5f;
}  // namespace

Chassis_SP Chassis_SP::chassis_sp;

/**
 * @brief 构造对象并清空运行时状态。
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
 * @brief 初始化电机控制环、跟随 PID 与 CAN 设备注册。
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
 * @brief 更新底盘模式，并在需要时重置相关状态。
 * @param mode 目标控制模式。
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
 * @brief 设置完整目标速度指令。
 * @param vx x 向平移速度，单位：m/s。
 * @param vy y 向平移速度，单位：m/s。
 * @param wz z 向旋转角速度，单位：rad/s。
 */
void Chassis_SP::SetTargetVelocity(float vx, float vy, float wz)
{
    target_vx_ = vx;
    target_vy_ = vy;
    target_wz_ = wz;
}

/**
 * @brief 仅设置平移速度指令。
 * @param vx x 向平移速度，单位：m/s。
 * @param vy y 向平移速度，单位：m/s。
 */
void Chassis_SP::SetTargetVelocity(float vx, float vy)
{
    target_vx_ = vx;
    target_vy_ = vy;
}

/**
 * @brief 仅设置旋转速度指令。
 * @param wz z 向旋转角速度，单位：rad/s。
 */
void Chassis_SP::SetTargetRotateVelocity(float wz)
{
    target_wz_ = wz;
}

/**
 * @brief 更新跟随/陀螺求解使用的航向误差输入。
 * @param yaw_error_deg 航向误差（角度制）。
 */
void Chassis_SP::SetYawErrorDeg(float yaw_error_deg)
{
    yaw_error_deg_ = Math_Wrap_Angle_Deg(yaw_error_deg);
}

/**
 * @brief 强制进入停止状态并清空控制相关状态。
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
 * @brief 处理单帧电机反馈数据。
 * @param device Motor_DJI 实例指针。
 * @param frame CAN 帧数据。
 */
ChassisDebugSnapshot_t Chassis_SP::GetDebugSnapshot() const
{
    ChassisDebugSnapshot_t snapshot = {};

    snapshot.fl_online = (motor_fl_.everRx != 0) ? 1U : 0U;
    snapshot.fr_online = (motor_fr_.everRx != 0) ? 1U : 0U;
    snapshot.bl_online = (motor_bl_.everRx != 0) ? 1U : 0U;
    snapshot.br_online = (motor_br_.everRx != 0) ? 1U : 0U;

    snapshot.fl_intensity = motor_fl_.intensity;
    snapshot.fr_intensity = motor_fr_.intensity;
    snapshot.bl_intensity = motor_bl_.intensity;
    snapshot.br_intensity = motor_br_.intensity;

    snapshot.fl_target_rpm = motor_fl_.targetSpeed;
    snapshot.fr_target_rpm = motor_fr_.targetSpeed;
    snapshot.bl_target_rpm = motor_bl_.targetSpeed;
    snapshot.br_target_rpm = motor_br_.targetSpeed;

    snapshot.fl_real_rpm = motor_fl_.realSpeed;
    snapshot.fr_real_rpm = motor_fr_.realSpeed;
    snapshot.bl_real_rpm = motor_bl_.realSpeed;
    snapshot.br_real_rpm = motor_br_.realSpeed;

    return snapshot;
}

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
 * @brief 电机离线回调，将输出置零。
 * @param device Motor_DJI 实例指针。
 */
void Chassis_SP::MotorOfflineCallback(void* device)
{
    if (device == nullptr)
    {
        return;
    }

    Motor_DJI* motor = static_cast<Motor_DJI*>(device);
    motor->targetSpeed = 0.0f;
    motor->targetAngle = motor->realAngle;
    motor->Setzeroputput();
}

/**
 * @brief 在 CAN 设备管理器中注册四个底盘电机。
 */
void Chassis_SP::RegisterMotorCanDevices()
{
    // 注意核对底盘四个电机实际接入的 CAN 总线通道；这里默认都在同一路 CAN 上，可按需求修改配置。
    const CanType_e motor_bus = CAN_ChannelToType(CAN_BUS_CHASSIS_MOTOR_CHANNEL);

    memset(&can_fl_, 0, sizeof(can_fl_));
    can_fl_.bus = motor_bus;
    can_fl_.rx_id = Motor_DJI::GetFeedbackRxId(DJI_3508, FL_MOTOR_ID);
    can_fl_.tx_id = Motor_DJI::GetControlTxId(DJI_3508, FL_MOTOR_ID);
    can_fl_.is_ext = 0U;
    can_fl_.device_ptr = &motor_fl_;
    can_fl_.rx_callback = MotorRxCallback;
    can_fl_.offline_callback = MotorOfflineCallback;
    can_fl_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;
    CAN_RegisterDevice(&can_fl_);

    memset(&can_fr_, 0, sizeof(can_fr_));
    can_fr_.bus = motor_bus;
    can_fr_.rx_id = Motor_DJI::GetFeedbackRxId(DJI_3508, FR_MOTOR_ID);
    can_fr_.tx_id = Motor_DJI::GetControlTxId(DJI_3508, FR_MOTOR_ID);
    can_fr_.is_ext = 0U;
    can_fr_.device_ptr = &motor_fr_;
    can_fr_.rx_callback = MotorRxCallback;
    can_fr_.offline_callback = MotorOfflineCallback;
    can_fr_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;
    CAN_RegisterDevice(&can_fr_);

    memset(&can_bl_, 0, sizeof(can_bl_));
    can_bl_.bus = motor_bus;
    can_bl_.rx_id = Motor_DJI::GetFeedbackRxId(DJI_3508, BL_MOTOR_ID);
    can_bl_.tx_id = Motor_DJI::GetControlTxId(DJI_3508, BL_MOTOR_ID);
    can_bl_.is_ext = 0U;
    can_bl_.device_ptr = &motor_bl_;
    can_bl_.rx_callback = MotorRxCallback;
    can_bl_.offline_callback = MotorOfflineCallback;
    can_bl_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;
    CAN_RegisterDevice(&can_bl_);

    memset(&can_br_, 0, sizeof(can_br_));
    can_br_.bus = motor_bus;
    can_br_.rx_id = Motor_DJI::GetFeedbackRxId(DJI_3508, BR_MOTOR_ID);
    can_br_.tx_id = Motor_DJI::GetControlTxId(DJI_3508, BR_MOTOR_ID);
    can_br_.is_ext = 0U;
    can_br_.device_ptr = &motor_br_;
    can_br_.rx_callback = MotorRxCallback;
    can_br_.offline_callback = MotorOfflineCallback;
    can_br_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;
    CAN_RegisterDevice(&can_br_);
}

/**
 * @brief 计算跟随模式下的控制指令。
 * @details
 * 使用航向误差低通滤波 + 航向 PID 输出旋转分量，
 * 同时将上层平移指令旋转到当前底盘指令坐标系。
 */
void Chassis_SP::ComputeFollowMode()
{
    const float yaw_err_deg = Math_Wrap_Angle_Deg(yaw_error_deg_);
    const float yaw_err_rad = yaw_err_deg * DEG2RAD;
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
 * @brief 计算陀螺模式下的控制指令。
 * @details
 * 保留平移指令，并优先使用显式设置的目标角速度 wz。
 * 当目标 wz 接近 0 时，回退到配置的默认陀螺速度。
 */
void Chassis_SP::ComputeSpinMode()
{
    const float yaw_err_deg = Math_Wrap_Angle_Deg(yaw_error_deg_);
    const float yaw_err_rad = yaw_err_deg * DEG2RAD;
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
 * @brief 限制平移速度模长。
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
 * @brief 根据电机剩余转速裕量限制旋转速度。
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
 * @brief 将底盘指令解算为轮速目标，并估计实际底盘速度。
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

    motor_fl_.targetSpeed = Math_Constrain(motor_fl_.targetSpeed, -MAX_MOTOR_RPM, MAX_MOTOR_RPM);
    motor_fr_.targetSpeed = Math_Constrain(motor_fr_.targetSpeed, -MAX_MOTOR_RPM, MAX_MOTOR_RPM);
    motor_bl_.targetSpeed = Math_Constrain(motor_bl_.targetSpeed, -MAX_MOTOR_RPM, MAX_MOTOR_RPM);
    motor_br_.targetSpeed = Math_Constrain(motor_br_.targetSpeed, -MAX_MOTOR_RPM, MAX_MOTOR_RPM);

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
 * @brief 更新全部轮电机内部控制环。
 */
void Chassis_SP::UpdateMotors()
{
    motor_fl_.Handle();
    motor_fr_.Handle();
    motor_bl_.Handle();
    motor_br_.Handle();
}

/**
 * @brief 清空控制指令并强制轮电机输出为零。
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
 * @brief 在配置的 CAN 总线上发送分组后的 DJI 电机控制帧。
 */
void Chassis_SP::SendMotorCommand()
{
    const CanType_e motor_bus = CAN_ChannelToType(CAN_BUS_CHASSIS_MOTOR_CHANNEL);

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
        CAN_SendFrame(motor_bus, Motor_DJI::GetControlTxId(DJI_3508, 1U), 0U, tx_low, 8U);
    }
    if (has_high)
    {
        CAN_SendFrame(motor_bus, Motor_DJI::GetControlTxId(DJI_3508, 5U), 0U, tx_high, 8U);
    }
}

/**
 * @brief 根据当前模式执行一轮完整底盘控制周期。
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

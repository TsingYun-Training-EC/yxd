// GimbalTask.cpp
#include "GimbalTask.h"

#include "Driver_math.h"

#include <math.h>
#include <string.h>

namespace
{
    constexpr float kDegPerEncoderTick = 360.0f / 8192.0f;
    constexpr float kOutputMax = 30000.0f;
    constexpr float kPitchCompMax = 15000.0f;
}  // namespace

Gimbal_Pitch Gimbal_Pitch::pitch;
Gimbal_Yaw Gimbal_Yaw::yaw;

/* ============================== Pitch ============================== */

void Gimbal_Pitch::Init()
{
    motor_.Init(DJI_6020, PITCH_ID, PITCH_KP_S, PITCH_KI_S, PITCH_KD_S, PITCH_KP_A, PITCH_KI_A, PITCH_KD_A);

    motor_.EnablePositionLoop(1U);

    motor_.anglePid.Set_I_Separate_Threshold(PITCH_ANGLE_I_SEPARATE_TH);
    motor_.speedPid.Set_I_Separate_Threshold(PITCH_SPEED_I_SEPARATE_TH);
    motor_.anglePid.Set_I_Out_Max(PITCH_ANGLE_I_OUT_MAX);
    motor_.anglePid.Set_Out_Max(PITCH_ANGLE_OUT_MAX);
    motor_.speedPid.Set_I_Out_Max(PITCH_SPEED_I_OUT_MAX);

    encoder_boot_angle_deg_ = 0.0f;
    imu_zero_offset_deg_ = 0.0f;
    angle_deg_ = 0.0f;
    speed_deg_s_ = 0.0f;
    target_angle_deg_ = 0.0f;
    filtered_speed_deg_s_ = 0.0f;
    imu_aligned_ = 0U;
    homing_ = 1U;
    stay_zero_ticks_ = 0U;
    spinning_ = 0U;
    spin_w_rad_s_ = 0.0f;
    startup_ticks_ = 0U;
    mode_ = GIMBAL_MODE_STOP;

    ClearPid();
    RegisterCan();

    initialized_ = 1U;
}

void Gimbal_Pitch::Service(uint32_t now_ms)
{
    (void)now_ms;

    if (initialized_ == 0U)
        return;

    if (mode_ == GIMBAL_MODE_STOP)
    {
        Stop();
        SendMotorCommand();
        return;
    }

    if (startup_ticks_ < GIMBAL_STARTUP_DELAY_TICKS)
    {
        ++startup_ticks_;

        if (motor_.everRx != 0)
        {
            encoder_boot_angle_deg_ = ReadEncoderAngleDeg();
            angle_deg_ = encoder_boot_angle_deg_;
            target_angle_deg_ = encoder_boot_angle_deg_;
        }

        motor_.intensity = 0;
        ClearPid();
        SendMotorCommand();
        return;
    }

    if (homing_ != 0U)
    {
        UpdateHoming();
    }
    else if (imu_aligned_ == 0U)
    {
        AlignImuByEncoder();
    }

    if (UpdateFeedback() == 0U)
    {
        Stop();
        SendMotorCommand();
        return;
    }

    ApplyLimit();

    const float extra_current = CalcGravityComp() + CalcSpinComp();
    Handle(extra_current);
    SendMotorCommand();
}

void Gimbal_Pitch::SetMode(GimbalMode_e mode)
{
    if (mode_ == mode)
        return;

    mode_ = mode;
    if (mode_ == GIMBAL_MODE_STOP)
    {
        Stop();
    }
}

void Gimbal_Pitch::SetImuFeedback(const Gimbal_ImuFeedback_t& imu)
{
    imu_ = imu;
}

void Gimbal_Pitch::SetTargetAngle(float angle_deg)
{
    target_angle_deg_ = angle_deg;
    ApplyLimit();
}

void Gimbal_Pitch::AddTargetAngle(float delta_deg)
{
    target_angle_deg_ += delta_deg;
    ApplyLimit();
}

void Gimbal_Pitch::SetSpinFeedback(uint8_t spinning, float spin_w_rad_s)
{
    spinning_ = spinning;
    spin_w_rad_s_ = spin_w_rad_s;
}

void Gimbal_Pitch::Stop()
{
    motor_.intensity = 0;
    target_angle_deg_ = angle_deg_;
    ClearPid();
}

void Gimbal_Pitch::OnMotorFeedback(const CAN_Frame_t* frame)
{
    if (frame == nullptr)
        return;

    uint8_t data[8] = {0};
    const uint8_t len = (frame->dlc > 8U) ? 8U : frame->dlc;
    memcpy(data, frame->data, len);

    motor_.RxFromCAN(data);
}

void Gimbal_Pitch::PackMotorCommand(uint8_t data[8])
{
    motor_.PackData(data);
}

void Gimbal_Pitch::RegisterCan()
{
    memset(&motor_can_, 0, sizeof(motor_can_));

    motor_can_.bus = CAN_ChannelToType(CAN_BUS_GIMBAL_MOTOR_CHANNEL);
    motor_can_.rx_id = Motor_DJI::GetFeedbackRxId(DJI_6020, PITCH_ID);
    motor_can_.tx_id = Motor_DJI::GetControlTxId(DJI_6020, PITCH_ID);
    motor_can_.is_ext = 0U;
    motor_can_.device_ptr = this;
    motor_can_.rx_callback = Gimbal_Pitch::MotorRxCallback;
    motor_can_.offline_callback = Gimbal_Pitch::MotorOfflineCallback;
    motor_can_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;

    CAN_RegisterDevice(&motor_can_);
}

void Gimbal_Pitch::SendMotorCommand()
{
    uint8_t tx_data[8] = {0};

    Motor_DJI::ClearTxFrame(tx_data);
    PackMotorCommand(tx_data);

    CAN_SendFrame(motor_can_.bus, motor_can_.tx_id, motor_can_.is_ext, tx_data, 8U);
}

float Gimbal_Pitch::ReadEncoderAngleDeg() const
{
    return Math_Wrap_Angle_Deg(motor_.realAngle - GIMBAL_PITCH_ZERO * kDegPerEncoderTick);
}

float Gimbal_Pitch::ReadEncoderSpeedDegS() const
{
    return motor_.realSpeed * 6.0f;
}

void Gimbal_Pitch::AlignImuByEncoder()
{
    if (imu_.valid == 0U)
        return;

    encoder_boot_angle_deg_ = ReadEncoderAngleDeg();
    imu_zero_offset_deg_ = imu_.pitch_deg - encoder_boot_angle_deg_;
    target_angle_deg_ = angle_deg_;
    imu_aligned_ = 1U;

    ClearPid();
}

void Gimbal_Pitch::UpdateHoming()
{
    const float encoder_angle = ReadEncoderAngleDeg();
    const float encoder_speed = ReadEncoderSpeedDegS();

    target_angle_deg_ = 0.0f;

    if ((fabsf(encoder_angle) < GIMBAL_HOMING_THRESHOLD) &&
        (fabsf(encoder_speed) < 1.0f))
    {
        ++stay_zero_ticks_;

        if ((stay_zero_ticks_ > GIMBAL_STAY_AT_ZERO_TICKS) &&
            (imu_.valid != 0U))
        {
            encoder_boot_angle_deg_ = encoder_angle;
            imu_zero_offset_deg_ = imu_.pitch_deg - encoder_angle;
            imu_aligned_ = 1U;
            homing_ = 0U;
            target_angle_deg_ = 0.0f;
            ClearPid();
        }
    }
    else
    {
        stay_zero_ticks_ = 0U;
    }
}

uint8_t Gimbal_Pitch::UpdateFeedback()
{
    if (homing_ != 0U)
    {
        if (motor_.everRx == 0)
        {
            return 0U;
        }

        angle_deg_ = ReadEncoderAngleDeg();
        speed_deg_s_ = ReadEncoderSpeedDegS();
        filtered_speed_deg_s_ = Math_Lerp(filtered_speed_deg_s_, speed_deg_s_, PITCH_FILTER_ALPHA);
        return 1U;
    }

    if ((imu_aligned_ == 0U) || (imu_.valid == 0U))
    {
        return 0U;
    }

    angle_deg_ = Math_Wrap_Angle_Deg((imu_.pitch_deg - imu_zero_offset_deg_) * GIMBAL_PITCH_IMU_ANGLE_DIR);
    speed_deg_s_ = imu_.pitch_speed_deg_s * GIMBAL_PITCH_IMU_SPEED_DIR;
    filtered_speed_deg_s_ = Math_Lerp(filtered_speed_deg_s_, speed_deg_s_, PITCH_FILTER_ALPHA);

    return 1U;
}

void Gimbal_Pitch::ApplyLimit()
{
    target_angle_deg_ = Math_Constrain(target_angle_deg_, GIMBAL_PITCH_MIN, GIMBAL_PITCH_MAX);
}

float Gimbal_Pitch::CalcGravityComp() const
{
    const float angle_rad = (angle_deg_ + PITCH_INSTALL_PHI) * DEG2RAD;

    const float gravity = -PITCH_MASS * 9.80665f * PITCH_ARM_LENGTH *
                          cosf(angle_rad) * PITCH_GRAVITY_GAIN * 6000.0f;

    const float spring = PITCH_SPRING_K * (angle_deg_ - PITCH_SPRING_REST_ANGLE);

    return Math_Constrain(gravity + spring, -kPitchCompMax, kPitchCompMax);
}

float Gimbal_Pitch::CalcSpinComp() const
{
    if (spinning_ == 0U)
        return 0.0f;

    return -(spin_w_rad_s_ * spin_w_rad_s_ * PITCH_SPIN_COMP);
}

void Gimbal_Pitch::Handle(float extra_current)
{
    if ((motor_.everRx == 0) || (motor_.is_safety_stop != 0U))
    {
        motor_.intensity = 0;
        return;
    }

    const float error = Math_Wrap_Angle_Deg(target_angle_deg_ - angle_deg_);

    motor_.anglePid.Set_Target(angle_deg_ + error);
    motor_.anglePid.Set_Now(angle_deg_);
    motor_.anglePid.TIM_Adjust_PeriodElapsedCallback();

    motor_.targetSpeed = motor_.anglePid.Get_Out();

    motor_.speedPid.Set_Target(motor_.targetSpeed);
    motor_.speedPid.Set_Now(filtered_speed_deg_s_);
    motor_.speedPid.TIM_Adjust_PeriodElapsedCallback();

    const float output = (motor_.speedPid.Get_Out() + extra_current) * GIMBAL_PITCH_OUTPUT_DIR;
    motor_.intensity = static_cast<int16_t>(Math_Constrain(output, -kOutputMax, kOutputMax));
}

void Gimbal_Pitch::ClearPid()
{
    motor_.anglePid.Set_Integral_Error(0.0f);
    motor_.speedPid.Set_Integral_Error(0.0f);
}

void Gimbal_Pitch::MotorRxCallback(void* device, const CAN_Frame_t* frame)
{
    if (device == nullptr)
        return;
    static_cast<Gimbal_Pitch*>(device)->OnMotorFeedback(frame);
}

void Gimbal_Pitch::MotorOfflineCallback(void* device)
{
    if (device == nullptr)
        return;
    static_cast<Gimbal_Pitch*>(device)->Stop();
}

/* =============================== Yaw =============================== */

void Gimbal_Yaw::Init()
{
    motor_.Init(DJI_6020, YAW_ID, YAW_KP_S, YAW_KI_S, YAW_KD_S, YAW_KP_A, YAW_KI_A, YAW_KD_A);

    motor_.EnablePositionLoop(1U);

    motor_.anglePid.Set_I_Separate_Threshold(YAW_ANGLE_I_SEPARATE_TH);
    motor_.speedPid.Set_I_Separate_Threshold(YAW_SPEED_I_SEPARATE_TH);
    motor_.anglePid.Set_I_Out_Max(YAW_ANGLE_I_OUT_MAX);
    motor_.speedPid.Set_I_Out_Max(YAW_SPEED_I_OUT_MAX);

    imu_zero_offset_deg_ = 0.0f;
    angle_deg_ = 0.0f;
    speed_deg_s_ = 0.0f;
    target_angle_deg_ = 0.0f;
    filtered_speed_deg_s_ = 0.0f;
    homing_ = 1U;
    stay_zero_ticks_ = 0U;
    spinning_ = 0U;
    spin_w_rad_s_ = 0.0f;
    startup_ticks_ = 0U;
    mode_ = GIMBAL_MODE_STOP;

    ClearPid();
    RegisterCan();

    initialized_ = 1U;
}

void Gimbal_Yaw::Service(uint32_t now_ms)
{
    (void)now_ms;

    if (initialized_ == 0U)
        return;

    if (mode_ == GIMBAL_MODE_STOP)
    {
        Stop();
        SendMotorCommand();
        return;
    }

    if (startup_ticks_ < GIMBAL_STARTUP_DELAY_TICKS)
    {
        ++startup_ticks_;
        motor_.intensity = 0;
        ClearPid();
        SendMotorCommand();
        return;
    }

    UpdateHoming();

    if (UpdateFeedback() == 0U)
    {
        Stop();
        SendMotorCommand();
        return;
    }

    const float extra_current = CalcSpinComp();
    Handle(extra_current);
    SendMotorCommand();
}

void Gimbal_Yaw::SetMode(GimbalMode_e mode)
{
    if (mode_ == mode)
        return;

    mode_ = mode;
    if (mode_ == GIMBAL_MODE_STOP)
    {
        Stop();
    }
}

void Gimbal_Yaw::SetImuFeedback(const Gimbal_ImuFeedback_t& imu)
{
    imu_ = imu;
}

void Gimbal_Yaw::SetTargetAngle(float angle_deg)
{
    target_angle_deg_ = Math_Wrap_Angle_Deg(angle_deg);
}

void Gimbal_Yaw::AddTargetAngle(float delta_deg)
{
    target_angle_deg_ = Math_Wrap_Angle_Deg(target_angle_deg_ + delta_deg);
}

void Gimbal_Yaw::SetSpinFeedback(uint8_t spinning, float spin_w_rad_s)
{
    spinning_ = spinning;
    spin_w_rad_s_ = spin_w_rad_s;
}

void Gimbal_Yaw::Stop()
{
    motor_.intensity = 0;
    target_angle_deg_ = angle_deg_;
    ClearPid();
}

void Gimbal_Yaw::OnMotorFeedback(const CAN_Frame_t* frame)
{
    if (frame == nullptr)
        return;

    uint8_t data[8] = {0};
    const uint8_t len = (frame->dlc > 8U) ? 8U : frame->dlc;
    memcpy(data, frame->data, len);

    motor_.RxFromCAN(data);
}

void Gimbal_Yaw::OnRawMotorFeedback(uint16_t raw_angle, int16_t raw_speed)
{
    uint8_t data[8];
    Motor_DJI::BuildFeedbackFrame(raw_angle, raw_speed, data);
    motor_.RxFromCAN(data);
}

void Gimbal_Yaw::PackMotorCommand(uint8_t data[8])
{
    motor_.PackData(data);
}

void Gimbal_Yaw::RegisterCan()
{
    memset(&motor_can_, 0, sizeof(motor_can_));

    motor_can_.bus = CAN_ChannelToType(CAN_BUS_GIMBAL_MOTOR_CHANNEL);
    motor_can_.rx_id = Motor_DJI::GetFeedbackRxId(DJI_6020, YAW_ID);
    motor_can_.tx_id = Motor_DJI::GetControlTxId(DJI_6020, YAW_ID);
    motor_can_.is_ext = 0U;
    motor_can_.device_ptr = this;
    motor_can_.rx_callback = Gimbal_Yaw::MotorRxCallback;
    motor_can_.offline_callback = Gimbal_Yaw::MotorOfflineCallback;
    motor_can_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;

    CAN_RegisterDevice(&motor_can_);
}

void Gimbal_Yaw::SendMotorCommand()
{
    uint8_t tx_data[8] = {0};

    Motor_DJI::ClearTxFrame(tx_data);
    PackMotorCommand(tx_data);

    CAN_SendFrame(motor_can_.bus, motor_can_.tx_id, motor_can_.is_ext, tx_data, 8U);
}

float Gimbal_Yaw::ReadEncoderAngleDeg() const
{
    return Math_Wrap_Angle_Deg(motor_.realAngle - GIMBAL_YAW_ZERO * kDegPerEncoderTick);
}

float Gimbal_Yaw::ReadEncoderSpeedDegS() const
{
    return motor_.realSpeed * 6.0f;
}

void Gimbal_Yaw::UpdateHoming()
{
    if (homing_ == 0U)
        return;

    const float encoder_angle = ReadEncoderAngleDeg();
    const float encoder_speed = ReadEncoderSpeedDegS();

    target_angle_deg_ = 0.0f;

    if ((fabsf(encoder_angle) < GIMBAL_HOMING_THRESHOLD) &&
        (fabsf(encoder_speed) < 1.0f))
    {
        ++stay_zero_ticks_;

        if (stay_zero_ticks_ > GIMBAL_STAY_AT_ZERO_TICKS)
        {
            imu_zero_offset_deg_ = (imu_.valid != 0U) ? imu_.yaw_deg : 0.0f;
            homing_ = 0U;
            ClearPid();
        }
    }
    else
    {
        stay_zero_ticks_ = 0U;
    }
}

uint8_t Gimbal_Yaw::UpdateFeedback()
{
    if (homing_ != 0U)
    {
        angle_deg_ = ReadEncoderAngleDeg();
        speed_deg_s_ = ReadEncoderSpeedDegS();
    }
    else
    {
        if (imu_.valid == 0U)
        {
            return 0U;
        }

        angle_deg_ = Math_Wrap_Angle_Deg((imu_.yaw_deg - imu_zero_offset_deg_) * GIMBAL_YAW_IMU_ANGLE_DIR);
        speed_deg_s_ = imu_.yaw_speed_deg_s * GIMBAL_YAW_IMU_SPEED_DIR;
    }

    filtered_speed_deg_s_ = Math_Lerp(filtered_speed_deg_s_, speed_deg_s_, YAW_FILTER_ALPHA);
    return 1U;
}

float Gimbal_Yaw::CalcSpinComp() const
{
    if (spinning_ == 0U)
        return 0.0f;

    return spin_w_rad_s_ * YAW_SPIN_COMP;
}

void Gimbal_Yaw::Handle(float extra_current)
{
    if ((motor_.everRx == 0) || (motor_.is_safety_stop != 0U))
    {
        motor_.intensity = 0;
        return;
    }

    const float error = Math_Wrap_Angle_Deg(target_angle_deg_ - angle_deg_);

    motor_.anglePid.Set_Target(angle_deg_ + error);
    motor_.anglePid.Set_Now(angle_deg_);
    motor_.anglePid.TIM_Adjust_PeriodElapsedCallback();

    motor_.targetSpeed = motor_.anglePid.Get_Out();

    motor_.speedPid.Set_Target(motor_.targetSpeed);
    motor_.speedPid.Set_Now(filtered_speed_deg_s_);
    motor_.speedPid.TIM_Adjust_PeriodElapsedCallback();

    const float output = (motor_.speedPid.Get_Out() + extra_current) * GIMBAL_YAW_OUTPUT_DIR;
    motor_.intensity = static_cast<int16_t>(Math_Constrain(output, -kOutputMax, kOutputMax));
}

void Gimbal_Yaw::ClearPid()
{
    motor_.anglePid.Set_Integral_Error(0.0f);
    motor_.speedPid.Set_Integral_Error(0.0f);
}

void Gimbal_Yaw::MotorRxCallback(void* device, const CAN_Frame_t* frame)
{
    if (device == nullptr)
        return;
    static_cast<Gimbal_Yaw*>(device)->OnMotorFeedback(frame);
}

void Gimbal_Yaw::MotorOfflineCallback(void* device)
{
    if (device == nullptr)
        return;
    static_cast<Gimbal_Yaw*>(device)->Stop();
}

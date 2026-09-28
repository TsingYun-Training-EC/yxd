#include "GimbalPitch.h"

#include "Plot.h"

void GimbalPitch::Init(const GimbalPitch_Para& para)
{
    this->para = para;
    this->para.motor_para.use_ext_angle_feedback = this->para.motor_para.use_ext_speed_feedback = true;
    this->para.motor_para.power_type = PowerType::Gimbal;

    motor.Init(para.driver_para, para.motor_para, para.pid_para, name);
}

void GimbalPitch::Service(uint32_t)
{
    imu_in.refresh();
    pitch_target_in.refresh();

    Service_UpdateFeedback();
    Service_Control();

    Plot_Set(name, {motor.target.angle, motor.feedback.angle});
}

bool GimbalPitch::HealthCheck()
{
    return motor.HealthCheck();
}

TaskPara GimbalPitch::GetTaskPara()
{
    return {
        .period_ms = 1,
        .stack_words = 1024,
        .priority = kPriorityControl
    };
}

void GimbalPitch::RefreshPara(const PID_Controller_Para_t& pid_para)
{
    this->para.pid_para = pid_para;
    motor.RefreshPara(pid_para);
}

void GimbalPitch::Service_UpdateFeedback()
{
    if (imu_in.available())
    {
        // 传入外部反馈 (IMU)
        auto imu_attitude = *imu_in;
        motor.SetExtAngleFeedback(Math_Wrap_Angle_Deg_360(imu_attitude.angle.pitch));
        motor.SetExtSpeedFeedback(imu_attitude.pitch_speed() / 360.0f * 60.0f);
    }

    // 输出反馈值
    GimbalFeedback feedback = {.angle = motor.feedback.angle, .speed = motor.feedback.speed};
    pitch_feedback_out.setExpiry(100);
    pitch_feedback_out.write(feedback);
}

void GimbalPitch::Service_Control()
{
    bool work = pitch_target_in.available() && imu_in.available();
    if (!work)
    {
        motor.SetEnabled(false);
        return;
    }

    motor.SetEnabled(true);

    auto target = *pitch_target_in;

    // 重力补偿力矩计算
    auto imu_attitude = *imu_in;
    float gravity_compensation = para.gravity_compensation_torque * cos(imu_attitude.angle.pitch / 360.0f * (2.0f * PI));

    // 加速度前馈
    float acc_rad = target.acc / 360.0f * (2.0f * PI);
    float acc_torque = acc_rad * para.pitch_rotational_inertia;

    // 限位
    float target_angle = target.angle;
    if (motor.para.use_angle_limit)
    {
        // 计算软件限位范围(编码器)对应的IMU角度
        float imu_encoder_delta = imu_attitude.angle.pitch - motor.feedback.encoder_angle;
        float imu_angle_max = Math_Wrap_Angle_Deg(imu_encoder_delta + motor.para.angle_limit_max - para.angle_limit_zone);
        float imu_angle_min = Math_Wrap_Angle_Deg(imu_encoder_delta + motor.para.angle_limit_min + para.angle_limit_zone);

        Math_Constrain(&target_angle, imu_angle_min, imu_angle_max);
    }

    // 设置控制目标
    motor.target = {
        .angle = target_angle,
        .enable_angle_loop = true,
        .torque_ff = gravity_compensation + acc_torque,
        .speed_ff = target.speed / 360.0f * 60.0f  // 速度前馈
    };
}

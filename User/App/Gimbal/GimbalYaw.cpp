#include "GimbalYaw.h"

#include "Driver_math.h"
#include "Plot.h"

void GimbalYaw::Init(const GimbalYaw_Para& para)
{
    this->para = para;
    this->para.motor_para.use_ext_angle_feedback = this->para.motor_para.use_ext_speed_feedback = true;
    this->para.motor_para.power_type = PowerType::Gimbal;

    motor.Init(para.driver_para, this->para.motor_para, para.smc_para, name);
}

void GimbalYaw::Service(uint32_t)
{
    yaw_target_in.refresh();
    imu_in.refresh();

    Service_UpdateFeedback();
    Service_Control();

    Plot_Set(name, {motor.target.angle, motor.feedback.angle});
}

bool GimbalYaw::HealthCheck()
{
    return motor.HealthCheck();
}

TaskPara GimbalYaw::GetTaskPara()
{
    return {
        .period_ms = 1,
        .stack_words = 1024,
        .priority = kPriorityControl
    };
}

void GimbalYaw::Service_UpdateFeedback()
{
    if (motor_first_online && motor.Online())  // 首次收到电机反馈数据: 读取编码器值，计算与IMU角度的差值
    {
        float imu_yaw = imu_in.getOrDefault({}).angle.yaw;
        imu_zeropos_delta = Math_Wrap_Angle_Deg(motor.feedback.encoder_angle - imu_yaw);

        motor_first_online = false;
    }
    else if (motor_first_online && !motor.Online())
    {
    }
    else if (imu_in.available())
    {
        // 传入外部反馈 (IMU)
        auto imu_attitude = *imu_in;
        motor.SetExtAngleFeedback(Math_Wrap_Angle_Deg_360(imu_attitude.angle.yaw + imu_zeropos_delta));  // 转换到大yaw坐标系下
        motor.SetExtSpeedFeedback(imu_attitude.yaw_speed() / 360.0f * 60.0f);
    }

    // 输出反馈值
    GimbalFeedback feedback = {.angle = motor.feedback.angle, .speed = motor.feedback.speed};
    yaw_feedback_out.setExpiry(100);
    yaw_feedback_out.write(feedback);
}

void GimbalYaw::Service_Control()
{
    bool work = yaw_target_in.available() && imu_in.available();
    if (!work)
    {
        motor.SetEnabled(false);
        return;
    }

    motor.SetEnabled(true);

    auto target = *yaw_target_in;

    // 加速度前馈
    float acc_rad = target.acc / 360.0f * (2.0f * PI);
    float acc_torque = acc_rad * para.yaw_rotational_inertia;

    // 设置控制目标
    motor.target = {
        .speed = target.speed / 360.0f * 60.0f,
        .angle = target.angle,
        .enable_angle_loop = true,
        .torque_ff = acc_torque
    };
}

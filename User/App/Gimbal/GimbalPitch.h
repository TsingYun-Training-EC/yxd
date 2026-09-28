#ifndef GIMBAL_PITCH_H
#define GIMBAL_PITCH_H

#include "Attitude_Data.h"
#include "Motor_All.h"
#include "Messaging.h"
#include "Gimbal_Para.h"
#include "Task_Para.h"

using GimbalPitchMotor = Motor<DM_Motor_Driver, PID_Controller>;  // pitch电机类型 (请根据实际修改driver类型)

/**
 * @brief 云台Pitch轴控制
 * @details IMU反馈 / 双环PID控制
 */
class GimbalPitch
{
public:
    Input<GimbalTarget> pitch_target_in{};  // pitch目标输入
    Input<AttitudeData> imu_in{};           // IMU姿态数据输入

    Output<GimbalFeedback> pitch_feedback_out{};  // pitch状态反馈

    GimbalPitchMotor motor{};  // 电机对象

    GimbalPitch_Para para{};  // 参数

    const char* name = "Pitch";

public:
    void Init(const GimbalPitch_Para& para);

    void Service(uint32_t);

    bool HealthCheck();

    static TaskPara GetTaskPara();

    void RefreshPara(const PID_Controller_Para_t& pid_para);

private:
    void Service_UpdateFeedback();

    void Service_Control();
};

#endif  // GIMBAL_PITCH_H
#ifndef GIMBAL_YAW_H
#define GIMBAL_YAW_H

#include "Attitude_Data.h"
#include "Motor_All.h"
#include "Messaging.h"
#include "Gimbal_Para.h"
#include "Task_Para.h"

using GimbalYawMotor = Motor<DJI_Motor_Driver, SMC_Controller>;  // yaw电机类型 (请根据实际修改driver类型)

/**
 * @brief 云台Yaw轴控制
 * @details IMU反馈 / SMC控制
 */
class GimbalYaw
{
public:
    Input<GimbalTarget> yaw_target_in{};  // yaw目标输入
    Input<AttitudeData> imu_in{};         // IMU姿态数据输入

    Output<GimbalFeedback> yaw_feedback_out{};  // yaw状态反馈

    GimbalYawMotor motor{};  // 电机对象

    GimbalYaw_Para para{};  // 参数

    const char* name = "Yaw";

private:
    bool motor_first_online = true;
    float imu_zeropos_delta = 0.0f;

public:
    void Init(const GimbalYaw_Para& para);

    void Service(uint32_t);

    bool HealthCheck();

    static TaskPara GetTaskPara();

private:
    void Service_UpdateFeedback();

    void Service_Control();
};

#endif  // GIMBAL_YAW_H

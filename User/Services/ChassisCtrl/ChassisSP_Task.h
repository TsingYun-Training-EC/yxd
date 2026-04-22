#ifndef CHASSISSP_TASK_H
#define CHASSISSP_TASK_H

#include <stdint.h>
#include "MotorTask_DM.h"
#include "MotorTask_DJI.h"
#include "CANTask.h"

typedef enum
{
    CHASSIS_MODE_STOP = 0,
    CHASSIS_MODE_FOLLOW,
    CHASSIS_MODE_SPIN,
    CHASSIS_MODE_DEBUG,
} Chassis_Mode_e;

class Chassis_SP
{
public:
    static Chassis_SP chassis_sp;

    Chassis_SP();
    void Init();
    void Service();

    void SetMode(Chassis_Mode_e mode);
    void SetTargetVelocity(float vx, float vy, float wz);
    void SetTargetVelocity(float vx, float vy);
    void SetTargetRotateVelocity(float wz);
    void Stop();

    Chassis_Mode_e GetMode() const
    {
        return mode_;
    };

private:
    static void MotorRxCallback(void* device, const CAN_Frame_t* frame);
    static void MotorOfflineCallback(void* device);

    void RegisterMotorCanDevices();
    void ComputeFollowMode();
    void ComputeSpinMode();
    void LimitTranslationSpeed();
    void LimitRotationSpeed();
    void DecodeWheelSpeed();
    void UpdateMotors();
    void SendMotorCommand();
    void ClearMotorCommand();

private:
    Motor_DJI motor_fl_;
    Motor_DJI motor_fr_;
    Motor_DJI motor_bl_;
    Motor_DJI motor_br_;

    CAN_Device_t can_fl_;
    CAN_Device_t can_fr_;
    CAN_Device_t can_bl_;
    CAN_Device_t can_br_;

    Chassis_Mode_e mode_;

    float target_vx_;
    float target_vy_;
    float target_wz_;

    float actual_vx_;
    float actual_vy_;
    float actual_wz_;

    float yaw_error_deg_;
};
#endif  // CHASSIS_TASK_H
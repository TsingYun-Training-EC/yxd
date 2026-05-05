// GimbalTask.h
#ifndef GIMBAL_TASK_H
#define GIMBAL_TASK_H

#include "CANTask.h"
#include "MotorTask_DJI.h"
#include "board_params.h"
#include "monitor_params.h"
#include "gimbal_params.h"

#include <stdint.h>

typedef enum
{
    GIMBAL_MODE_STOP = 0,
    GIMBAL_MODE_REMOTE,
    GIMBAL_MODE_AUTOAIM,
    GIMBAL_MODE_DEBUG,
} GimbalMode_e;

typedef struct
{
    float pitch_deg;
    float yaw_deg;
    float pitch_speed_deg_s;
    float yaw_speed_deg_s;
    uint8_t valid;
} Gimbal_ImuFeedback_t;

class Gimbal_Pitch
{
public:
    static Gimbal_Pitch pitch;

    void Init();
    void Service(uint32_t now_ms);

    void SetMode(GimbalMode_e mode);
    void SetImuFeedback(const Gimbal_ImuFeedback_t& imu);
    void SetTargetAngle(float angle_deg);
    void AddTargetAngle(float delta_deg);
    void SetSpinFeedback(uint8_t spinning, float spin_w_rad_s);
    void Stop();

    void OnMotorFeedback(const CAN_Frame_t* frame);
    void PackMotorCommand(uint8_t data[8]);

    float GetAngleDeg() const
    {
        return angle_deg_;
    }
    float GetTargetDeg() const
    {
        return target_angle_deg_;
    }
    int16_t GetOutput() const
    {
        return motor_.intensity;
    }
    GimbalMode_e GetMode() const
    {
        return mode_;
    }

private:
    static void MotorRxCallback(void* device, const CAN_Frame_t* frame);
    static void MotorOfflineCallback(void* device);

    void RegisterCan();
    void SendMotorCommand();

    float ReadEncoderAngleDeg() const;
    float ReadEncoderSpeedDegS() const;
    void AlignImuByEncoder();
    void UpdateHoming();
    uint8_t UpdateFeedback();
    void ApplyLimit();
    float CalcGravityComp() const;
    float CalcSpinComp() const;
    void Handle(float extra_current);
    void ClearPid();

private:
    Motor_DJI motor_;
    CAN_Device_t motor_can_{};

    Gimbal_ImuFeedback_t imu_{};

    float encoder_boot_angle_deg_ = 0.0f;
    float imu_zero_offset_deg_ = 0.0f;

    float angle_deg_ = 0.0f;
    float speed_deg_s_ = 0.0f;
    float target_angle_deg_ = 0.0f;
    float filtered_speed_deg_s_ = 0.0f;

    uint8_t imu_aligned_ = 0U;
    uint8_t homing_ = 1U;
    uint16_t stay_zero_ticks_ = 0U;
    uint8_t spinning_ = 0U;
    float spin_w_rad_s_ = 0.0f;

    uint32_t startup_ticks_ = 0U;
    uint8_t initialized_ = 0U;
    GimbalMode_e mode_ = GIMBAL_MODE_STOP;
};

class Gimbal_Yaw
{
public:
    static Gimbal_Yaw yaw;

    void Init();
    void Service(uint32_t now_ms);

    void SetMode(GimbalMode_e mode);
    void SetImuFeedback(const Gimbal_ImuFeedback_t& imu);
    void SetTargetAngle(float angle_deg);
    void AddTargetAngle(float delta_deg);
    void SetSpinFeedback(uint8_t spinning, float spin_w_rad_s);
    void Stop();

    void OnMotorFeedback(const CAN_Frame_t* frame);
    void OnRawMotorFeedback(uint16_t raw_angle, int16_t raw_speed);
    void PackMotorCommand(uint8_t data[8]);

    float GetAngleDeg() const
    {
        return angle_deg_;
    }
    float GetTargetDeg() const
    {
        return target_angle_deg_;
    }
    int16_t GetOutput() const
    {
        return motor_.intensity;
    }
    uint16_t GetRawAngle() const
    {
        return motor_.feedback.raw_angle;
    }
    int16_t GetRawSpeed() const
    {
        return motor_.feedback.raw_speed;
    }
    GimbalMode_e GetMode() const
    {
        return mode_;
    }

private:
    static void MotorRxCallback(void* device, const CAN_Frame_t* frame);
    static void MotorOfflineCallback(void* device);

    void RegisterCan();
    void SendMotorCommand();

    float ReadEncoderAngleDeg() const;
    float ReadEncoderSpeedDegS() const;
    void UpdateHoming();
    uint8_t UpdateFeedback();
    float CalcSpinComp() const;
    void Handle(float extra_current);
    void ClearPid();

private:
    Motor_DJI motor_;
    CAN_Device_t motor_can_{};

    Gimbal_ImuFeedback_t imu_{};

    float imu_zero_offset_deg_ = 0.0f;
    float angle_deg_ = 0.0f;
    float speed_deg_s_ = 0.0f;
    float target_angle_deg_ = 0.0f;
    float filtered_speed_deg_s_ = 0.0f;

    uint8_t homing_ = 1U;
    uint16_t stay_zero_ticks_ = 0U;

    uint8_t spinning_ = 0U;
    float spin_w_rad_s_ = 0.0f;

    uint32_t startup_ticks_ = 0U;
    uint8_t initialized_ = 0U;
    GimbalMode_e mode_ = GIMBAL_MODE_STOP;
};

#endif /* GIMBAL_TASK_H */

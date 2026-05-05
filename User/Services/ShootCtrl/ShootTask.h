#ifndef SHOOT_TASK_H
#define SHOOT_TASK_H

#include "CANTask.h"
#include "JudgeTask.h"
#include "MotorTask_DJI.h"
#include "MotorTask_DM.h"
#include "board_params.h"
#include "monitor_params.h"
#include "shoot_params.h"

#include <stdint.h>

typedef enum
{
    SHOOT_MODE_STOP = 0,
    SHOOT_MODE_FRIC_READY = 1,
    SHOOT_MODE_SINGLE = 2,
    SHOOT_MODE_CONTINUOUS = 3,
    SHOOT_MODE_AUTOAIM = 4,
    SHOOT_MODE_DEBUG = 5,
} ShootMode_e;

typedef struct
{
    ShootMode_e mode;
    uint8_t fric_on;
    uint8_t fric_enabled;
    uint8_t blocked;
    uint8_t can_fire;

    float heat;
    float heat_limit;
    float cooling_rate;

    float fric_speed_rpm;
    float stir_angle_deg;
    float stir_target_deg;
    float stir_speed_rpm;
} ShootStatus_t;

class Shoot
{
public:
    static Shoot shoot;

    Shoot();

    void Init();
    void Reset();
    void Service(uint32_t now_ms);

    void Stop();
    void SetMode(ShootMode_e mode);
    void SetFricEnabled(uint8_t enabled);
    void SetFireCommand(uint8_t pressed);
    void SetAutoAimFire(uint8_t pressed);
    void SetFricSpeedRpm(float rpm);
    void FireOnce();

    const ShootStatus_t& GetStatus() const
    {
        return status_;
    }

    float GetHeat() const
    {
        return local_heat_;
    }

    float GetHeatLimit() const
    {
        return heat_limit_;
    }

    uint8_t IsReadyToFire() const
    {
        return CanFire();
    }

private:
    static void DjiMotorRxCallback(void* device, const CAN_Frame_t* frame);
    static void DjiMotorOfflineCallback(void* device);
    static void DmMotorRxCallback(void* device, const CAN_Frame_t* frame);
    static void DmMotorOfflineCallback(void* device);

    void RegisterCanDevices();
    void ResetState();

    void UpdateHeat(uint32_t dt_ms);
    void UpdateFricEnable(uint32_t now_ms);
    void ApplyModeCommand();
    void UpdateJamDetect();
    void UpdateMotors();
    void SendMotorCommands();
    void RefreshStatus();

    void SetFricTarget(uint8_t on);
    void SetFeederPositionTarget(float angle_deg);
    void SetFeederSpeedTarget(float speed_rpm);
    void SetSpeedFire(uint8_t enable);
    void AlignFeederPhase();
    void TryStepFire();
    uint8_t CanFire() const;

    void SendDmMotor(Motor_DM& motor);

private:
    Motor_DJI stir_;
    Motor_DM fric_l_;
    Motor_DM fric_r_;
    Motor_DM fric_m_;

    CAN_Device_t can_stir_{};
    CAN_Device_t can_fric_l_{};
    CAN_Device_t can_fric_r_{};
    CAN_Device_t can_fric_m_{};

    CanType_e stir_bus_ = CAN_TYPE_1;
    CanType_e fric_bus_ = CAN_TYPE_1;

    ShootMode_e mode_ = SHOOT_MODE_STOP;
    ShootStatus_t status_{};

    uint8_t initialized_ = 0U;
    uint8_t fire_cmd_ = 0U;
    uint8_t last_fire_cmd_ = 0U;
    uint8_t autoaim_fire_ = 0U;
    uint8_t single_request_ = 0U;

    uint8_t fric_on_ = 0U;
    uint8_t fric_enabled_ = 0U;
    uint8_t fric_step_ = 0U;
    uint32_t last_fric_enable_ms_ = 0U;
    float fric_speed_rpm_ = 7000.0f;

    uint8_t speed_fire_active_ = 0U;
    uint16_t shoot_cd_ticks_ = 0U;

    float local_heat_ = 0.0f;
    float heat_limit_ = SHOOT_HEAT_LIMIT;
    float cooling_rate_ = 20.0f;
    float last_stir_angle_for_heat_ = 0.0f;

    uint8_t jam_blocked_ = 0U;
    uint16_t jam_check_ticks_ = 0U;
    uint16_t jam_recover_ticks_ = 0U;
    float jam_restore_angle_ = 0.0f;

    uint8_t dm_send_index_ = 0U;
    uint32_t last_service_ms_ = 0U;
};

#endif /* SHOOT_TASK_H */

#include "ShootTask.h"

#include "Driver_math.h"
#include "infantry_config.h"

#include <string.h>

namespace
{
    float GetHeatPerShot()
    {
#if defined(HERO)
        return 100.0f;
#else
        return SHOOT_HEAT_PER_SHOT_17MM;
#endif
    }

    float GetFallbackHeatLimit()
    {
#if defined(HERO)
        return 200.0f;
#elif defined(SENTRY)
        return 260.0f;
#elif defined(ONE_TO_ONE)
        return 80.0f;
#elif defined(BURST)
        return SHOOT_HEAT_LIMIT;
#else
        return 88.0f;
#endif
    }

    float GetFallbackCoolingRate()
    {
#if defined(HERO)
        return 24.0f;
#elif defined(SENTRY)
        return 30.0f;
#elif defined(ONE_TO_ONE)
        return 12.0f;
#elif defined(BURST)
        return 14.0f;
#else
        return SHOOT_COOLING_RATE_DEFAULT;
#endif
    }

    float GetJudgeHeat()
    {
#if defined(HERO)
        return static_cast<float>(Judge::judge.Data.PowerHeat.shooter_42mm_barrel_heat);
#else
        return static_cast<float>(Judge::judge.Data.PowerHeat.shooter_17mm_1_barrel_heat);
#endif
    }

    void CopyFrameData(const CAN_Frame_t* frame, uint8_t data[8])
    {
        memset(data, 0, 8U);

        if (frame == nullptr)
        {
            return;
        }

        uint8_t len = frame->dlc;
        if (len > 8U)
        {
            len = 8U;
        }

        memcpy(data, frame->data, len);
    }
}  // namespace

Shoot Shoot::shoot;

Shoot::Shoot()
{
}

void Shoot::Init()
{
    stir_.Init(DJI_2006, STIR_ID, STIR_S_KP, STIR_S_KI, STIR_S_KD, STIR_A_KP, STIR_A_KI, STIR_A_KD);
    stir_.EnablePositionLoop(1U);

    fric_l_.Init(DM_Motor_SPD, FRIC_L_ID_M, FRIC_L_ID_C);
    fric_r_.Init(DM_Motor_SPD, FRIC_R_ID_M, FRIC_R_ID_C);
    fric_m_.Init(DM_Motor_SPD, FRIC_M_ID_M, FRIC_M_ID_C);

    RegisterCanDevices();

    initialized_ = 1U;
    ResetState();
}

void Shoot::Reset()
{
    ResetState();
}

void Shoot::Service(uint32_t now_ms)
{
    if (initialized_ == 0U)
    {
        return;
    }

    uint32_t dt_ms = 1U;
    if (last_service_ms_ != 0U)
    {
        dt_ms = now_ms - last_service_ms_;
        if (dt_ms == 0U)
        {
            dt_ms = 1U;
        }
        else if (dt_ms > 100U)
        {
            dt_ms = 100U;
        }
    }
    last_service_ms_ = now_ms;

    UpdateHeat(dt_ms);
    UpdateFricEnable(now_ms);
    ApplyModeCommand();
    UpdateJamDetect();
    UpdateMotors();
    SendMotorCommands();
    RefreshStatus();
}

void Shoot::Stop()
{
    mode_ = SHOOT_MODE_STOP;
    fire_cmd_ = 0U;
    last_fire_cmd_ = 0U;
    autoaim_fire_ = 0U;
    single_request_ = 0U;

    fric_on_ = 0U;
    fric_enabled_ = 0U;
    fric_step_ = 0U;
    SetFricTarget(0U);

    SetSpeedFire(0U);
    SetFeederPositionTarget(stir_.realAngle);
}

void Shoot::SetMode(ShootMode_e mode)
{
    if (mode == SHOOT_MODE_STOP)
    {
        Stop();
        return;
    }

    mode_ = mode;
    fric_on_ = 1U;
    SetFricTarget(1U);

    if ((mode_ != SHOOT_MODE_CONTINUOUS) && (mode_ != SHOOT_MODE_AUTOAIM))
    {
        SetSpeedFire(0U);
    }
}

void Shoot::SetFricEnabled(uint8_t enabled)
{
    if (enabled != 0U)
    {
        fric_on_ = 1U;
        SetFricTarget(1U);

        if (mode_ == SHOOT_MODE_STOP)
        {
            mode_ = SHOOT_MODE_FRIC_READY;
        }

        return;
    }

    fric_on_ = 0U;
    fric_enabled_ = 0U;
    fric_step_ = 0U;
    SetSpeedFire(0U);
    SetFricTarget(0U);

    if (mode_ != SHOOT_MODE_STOP)
    {
        mode_ = SHOOT_MODE_STOP;
    }
}

void Shoot::SetFireCommand(uint8_t pressed)
{
    fire_cmd_ = pressed ? 1U : 0U;
}

void Shoot::SetAutoAimFire(uint8_t pressed)
{
    autoaim_fire_ = pressed ? 1U : 0U;
}

void Shoot::SetFricSpeedRpm(float rpm)
{
    if (rpm < 0.0f)
    {
        rpm = 0.0f;
    }

    fric_speed_rpm_ = rpm;

    if (fric_on_ != 0U)
    {
        SetFricTarget(1U);
    }
}

void Shoot::FireOnce()
{
    single_request_ = 1U;
    SetMode(SHOOT_MODE_SINGLE);
}

void Shoot::RegisterCanDevices()
{
    stir_bus_ = CAN_ChannelToType(SHOOT_CAN_STIR_CHANNEL);
    fric_bus_ = CAN_ChannelToType(SHOOT_CAN_FRIC_CHANNEL);

    memset(&can_stir_, 0, sizeof(can_stir_));
    can_stir_.bus = stir_bus_;
    can_stir_.rx_id = Motor_DJI::GetFeedbackRxId(DJI_2006, STIR_ID);
    can_stir_.tx_id = Motor_DJI::GetControlTxId(DJI_2006, STIR_ID);
    can_stir_.is_ext = 0U;
    can_stir_.device_ptr = &stir_;
    can_stir_.rx_callback = Shoot::DjiMotorRxCallback;
    can_stir_.offline_callback = Shoot::DjiMotorOfflineCallback;
    can_stir_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;
    CAN_RegisterDevice(&can_stir_);

    memset(&can_fric_l_, 0, sizeof(can_fric_l_));
    can_fric_l_.bus = fric_bus_;
    can_fric_l_.rx_id = fric_l_.MasterID;
    can_fric_l_.tx_id = fric_l_.CAN_ID_Tx;
    can_fric_l_.is_ext = 0U;
    can_fric_l_.device_ptr = &fric_l_;
    can_fric_l_.rx_callback = Shoot::DmMotorRxCallback;
    can_fric_l_.offline_callback = Shoot::DmMotorOfflineCallback;
    can_fric_l_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;
    CAN_RegisterDevice(&can_fric_l_);

    memset(&can_fric_r_, 0, sizeof(can_fric_r_));
    can_fric_r_.bus = fric_bus_;
    can_fric_r_.rx_id = fric_r_.MasterID;
    can_fric_r_.tx_id = fric_r_.CAN_ID_Tx;
    can_fric_r_.is_ext = 0U;
    can_fric_r_.device_ptr = &fric_r_;
    can_fric_r_.rx_callback = Shoot::DmMotorRxCallback;
    can_fric_r_.offline_callback = Shoot::DmMotorOfflineCallback;
    can_fric_r_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;
    CAN_RegisterDevice(&can_fric_r_);

    memset(&can_fric_m_, 0, sizeof(can_fric_m_));
    can_fric_m_.bus = fric_bus_;
    can_fric_m_.rx_id = fric_m_.MasterID;
    can_fric_m_.tx_id = fric_m_.CAN_ID_Tx;
    can_fric_m_.is_ext = 0U;
    can_fric_m_.device_ptr = &fric_m_;
    can_fric_m_.rx_callback = Shoot::DmMotorRxCallback;
    can_fric_m_.offline_callback = Shoot::DmMotorOfflineCallback;
    can_fric_m_.offline_timeout_ms = MOTOR_LOST_TIMEOUT;
    CAN_RegisterDevice(&can_fric_m_);
}

void Shoot::ResetState()
{
    mode_ = SHOOT_MODE_STOP;
    status_ = {};

    fire_cmd_ = 0U;
    last_fire_cmd_ = 0U;
    autoaim_fire_ = 0U;
    single_request_ = 0U;

    fric_on_ = 0U;
    fric_enabled_ = 0U;
    fric_step_ = 0U;
    last_fric_enable_ms_ = 0U;
    fric_speed_rpm_ = SHOOT_FRIC_DEFAULT_RPM;

    speed_fire_active_ = 0U;
    shoot_cd_ticks_ = 20U;

    heat_limit_ = GetFallbackHeatLimit();
    cooling_rate_ = GetFallbackCoolingRate();
    local_heat_ = Judge::judge.NormalOnline() ? GetJudgeHeat() : 0.0f;
    last_stir_angle_for_heat_ = stir_.realAngle;

    jam_blocked_ = 0U;
    jam_check_ticks_ = 0U;
    jam_recover_ticks_ = 0U;
    jam_restore_angle_ = stir_.realAngle;

    dm_send_index_ = 0U;
    last_service_ms_ = 0U;

    SetFricTarget(0U);
    SetFeederPositionTarget(stir_.realAngle);
    RefreshStatus();
}

void Shoot::UpdateHeat(uint32_t dt_ms)
{
    const uint8_t judge_online = Judge::judge.NormalOnline() ? 1U : 0U;

    const float judge_limit = static_cast<float>(Judge::judge.Data.RobotStatus.shooter_barrel_heat_limit);
    const float judge_cooling = static_cast<float>(Judge::judge.Data.RobotStatus.shooter_barrel_cooling_value);
    const float judge_heat = GetJudgeHeat();

    if ((judge_online != 0U) && (judge_limit > 0.0f))
    {
        heat_limit_ = judge_limit;
        cooling_rate_ = judge_cooling > 0.0f ? judge_cooling : GetFallbackCoolingRate();
    }
    else
    {
        heat_limit_ = GetFallbackHeatLimit();
        cooling_rate_ = GetFallbackCoolingRate();
    }

    float delta_angle = stir_.realAngle - last_stir_angle_for_heat_;

    if (Math_Abs(delta_angle) > SHOOT_HEAT_SYNC_JUMP_DEG)
    {
        last_stir_angle_for_heat_ = stir_.realAngle;
    }
    else if (Math_Abs(delta_angle) >= STIR_STEP_ANGLE)
    {
        const int bullet_count = static_cast<int>(Math_Abs(delta_angle) / STIR_STEP_ANGLE);

        if (delta_angle > 0.0f)
        {
            local_heat_ += static_cast<float>(bullet_count) * GetHeatPerShot();
            last_stir_angle_for_heat_ += static_cast<float>(bullet_count) * STIR_STEP_ANGLE;
        }
        else
        {
            last_stir_angle_for_heat_ -= static_cast<float>(bullet_count) * STIR_STEP_ANGLE;
        }
    }

    const float cool_step = cooling_rate_ * static_cast<float>(dt_ms) / 1000.0f;
    if (local_heat_ > cool_step)
    {
        local_heat_ -= cool_step;
    }
    else
    {
        local_heat_ = 0.0f;
    }

    if ((judge_online != 0U) && (judge_heat > local_heat_))
    {
        local_heat_ = judge_heat;
    }
}

void Shoot::UpdateFricEnable(uint32_t now_ms)
{
    const uint8_t all_online = ((fric_l_.everRx != 0) && (fric_r_.everRx != 0) && (fric_m_.everRx != 0)) ? 1U : 0U;

    if (fric_on_ == 0U)
    {
        fric_enabled_ = 0U;
        fric_step_ = 0U;
        last_fric_enable_ms_ = now_ms;
        return;
    }

    if ((fric_enabled_ != 0U) && (all_online != 0U))
    {
        return;
    }

    if ((now_ms - last_fric_enable_ms_) < SHOOT_FRIC_ENABLE_INTERVAL_MS)
    {
        return;
    }
    last_fric_enable_ms_ = now_ms;

    switch (fric_step_)
    {
        case 0:
            fric_l_.CmdClearError();
            SendDmMotor(fric_l_);
            fric_step_++;
            break;

        case 1:
            fric_r_.CmdClearError();
            SendDmMotor(fric_r_);
            fric_step_++;
            break;

        case 2:
            fric_m_.CmdClearError();
            SendDmMotor(fric_m_);
            fric_step_++;
            break;

        case 3:
            fric_l_.CmdEnable();
            SendDmMotor(fric_l_);
            fric_step_++;
            break;

        case 4:
            fric_r_.CmdEnable();
            SendDmMotor(fric_r_);
            fric_step_++;
            break;

        case 5:
        default:
            fric_m_.CmdEnable();
            SendDmMotor(fric_m_);
            fric_step_ = 0U;
            fric_enabled_ = all_online;
            break;
    }
}

void Shoot::ApplyModeCommand()
{
    if (shoot_cd_ticks_ > 0U)
    {
        shoot_cd_ticks_--;
    }

    const uint8_t fire_rising = ((fire_cmd_ != 0U) && (last_fire_cmd_ == 0U)) ? 1U : 0U;

    switch (mode_)
    {
        case SHOOT_MODE_STOP:
            SetSpeedFire(0U);
            SetFricTarget(0U);
            break;

        case SHOOT_MODE_FRIC_READY:
            SetSpeedFire(0U);
            break;

        case SHOOT_MODE_SINGLE:
            SetSpeedFire(0U);
            if ((single_request_ != 0U) || (fire_rising != 0U))
            {
                TryStepFire();
            }
            single_request_ = 0U;
            mode_ = fric_on_ ? SHOOT_MODE_FRIC_READY : SHOOT_MODE_STOP;
            break;

        case SHOOT_MODE_CONTINUOUS:
            SetSpeedFire(fire_cmd_);
            break;

        case SHOOT_MODE_AUTOAIM:
            SetSpeedFire(autoaim_fire_);
            break;

        case SHOOT_MODE_DEBUG:
            SetSpeedFire(fire_cmd_);
            break;

        default:
            Stop();
            break;
    }

    last_fire_cmd_ = fire_cmd_;
}

void Shoot::UpdateJamDetect()
{
    if (jam_blocked_ != 0U)
    {
        if (jam_recover_ticks_ > 0U)
        {
            jam_recover_ticks_--;
            return;
        }

        jam_blocked_ = 0U;
        jam_check_ticks_ = 0U;
        SetFeederPositionTarget(jam_restore_angle_);
        return;
    }

    if (fric_on_ == 0U)
    {
        jam_check_ticks_ = 0U;
        return;
    }

    uint8_t suspect = 0U;

    if (speed_fire_active_ != 0U)
    {
        suspect = ((Math_Abs(stir_.realSpeed) < SHOOT_JAM_SPEED_RPM) &&
                   (Math_Abs(stir_.feedback.torque_current) > SHOOT_JAM_TORQUE_NM)) ?
                      1U :
                      0U;
    }
    else
    {
        const float angle_error = stir_.targetAngle - stir_.realAngle;
        suspect = ((Math_Abs(angle_error) > SHOOT_JAM_ANGLE_ERR_DEG) &&
                   (Math_Abs(stir_.feedback.torque_current) > SHOOT_JAM_TORQUE_NM)) ?
                      1U :
                      0U;
    }

    if (suspect == 0U)
    {
        jam_check_ticks_ = 0U;
        return;
    }

    if (jam_check_ticks_ < SHOOT_JAM_CHECK_TICKS)
    {
        jam_check_ticks_++;
        return;
    }

    jam_blocked_ = 1U;
    jam_check_ticks_ = 0U;
    jam_recover_ticks_ = SHOOT_JAM_REVERSE_TICKS;

    if (speed_fire_active_ != 0U)
    {
        jam_restore_angle_ = Math_Ceil_To_Step(stir_.realAngle, STIR_STEP_ANGLE);
        SetSpeedFire(0U);
    }
    else
    {
        jam_restore_angle_ = stir_.targetAngle;
    }

    SetFeederPositionTarget(stir_.realAngle - STIR_STEP_ANGLE * SHOOT_JAM_REVERSE_RATIO);
}

void Shoot::UpdateMotors()
{
    fric_l_.Handle();
    fric_r_.Handle();
    fric_m_.Handle();
    stir_.Handle();
}

void Shoot::SendMotorCommands()
{
    uint8_t stir_data[8];

    Motor_DJI::ClearTxFrame(stir_data);
    stir_.PackData(stir_data);
    CAN_SendFrame(stir_bus_, can_stir_.tx_id, can_stir_.is_ext, stir_data, 8U);

    switch (dm_send_index_)
    {
        case 0:
            SendDmMotor(fric_l_);
            break;

        case 1:
            SendDmMotor(fric_r_);
            break;

        case 2:
        default:
            SendDmMotor(fric_m_);
            break;
    }

    dm_send_index_++;
    if (dm_send_index_ >= 3U)
    {
        dm_send_index_ = 0U;
    }
}

void Shoot::RefreshStatus()
{
    status_.mode = mode_;
    status_.fric_on = fric_on_;
    status_.fric_enabled = fric_enabled_;
    status_.blocked = jam_blocked_;
    status_.can_fire = CanFire();

    status_.heat = local_heat_;
    status_.heat_limit = heat_limit_;
    status_.cooling_rate = cooling_rate_;

    status_.fric_speed_rpm = fric_speed_rpm_;
    status_.stir_angle_deg = stir_.realAngle;
    status_.stir_target_deg = stir_.targetAngle;
    status_.stir_speed_rpm = stir_.realSpeed;
}

void Shoot::SetFricTarget(uint8_t on)
{
    const float target = on ? Math_Rpm_To_Reduced_Rad_S(fric_speed_rpm_, SHOOT_FRIC_DM_REDUCTION_RATE) : 0.0f;

    fric_l_.targetSpeed = target;
    fric_r_.targetSpeed = -target;
    fric_m_.targetSpeed = target;

    fric_l_.target.target_speed = fric_l_.targetSpeed;
    fric_r_.target.target_speed = fric_r_.targetSpeed;
    fric_m_.target.target_speed = fric_m_.targetSpeed;
}

void Shoot::SetFeederPositionTarget(float angle_deg)
{
    stir_.EnablePositionLoop(1U);

    stir_.targetAngle = angle_deg;
    stir_.targetSpeed = 0.0f;
}

void Shoot::SetFeederSpeedTarget(float speed_rpm)
{
    stir_.targetSpeed = speed_rpm;
}

void Shoot::SetSpeedFire(uint8_t enable)
{
    const uint8_t real_enable = ((enable != 0U) && (CanFire() != 0U)) ? 1U : 0U;

    if (real_enable != 0U)
    {
        if (speed_fire_active_ == 0U)
        {
            stir_.EnablePositionLoop(0U);
            speed_fire_active_ = 1U;
        }

        SetFeederSpeedTarget(SHOOT_FEED_SPEED_RPM);
        return;
    }

    if (speed_fire_active_ != 0U)
    {
        speed_fire_active_ = 0U;
        AlignFeederPhase();
    }

    SetFeederSpeedTarget(0.0f);
}

void Shoot::AlignFeederPhase()
{
    const float target = Math_Ceil_To_Step(stir_.realAngle, STIR_STEP_ANGLE);
    SetFeederPositionTarget(target);
}

void Shoot::TryStepFire()
{
    if (CanFire() == 0U)
    {
        return;
    }

    if (shoot_cd_ticks_ > 0U)
    {
        return;
    }

    const float angle_error = stir_.targetAngle - stir_.realAngle;
    if (Math_Abs(angle_error) > SHOOT_FEED_READY_ERR_DEG)
    {
        return;
    }

    SetFeederPositionTarget(stir_.targetAngle + STIR_STEP_ANGLE);
    shoot_cd_ticks_ = SHOOT_SINGLE_COOLDOWN_TICKS;
}

uint8_t Shoot::CanFire() const
{
    const uint8_t fric_online = ((fric_l_.everRx != 0) && (fric_r_.everRx != 0) && (fric_m_.everRx != 0)) ? 1U : 0U;
    const float heat_margin = heat_limit_ - local_heat_;
    const float heat_need = GetHeatPerShot() + SHOOT_HEAT_RESERVE_DEFAULT;

    if (fric_on_ == 0U)
    {
        return 0U;
    }

    if ((fric_enabled_ == 0U) || (fric_online == 0U))
    {
        return 0U;
    }

    if (jam_blocked_ != 0U)
    {
        return 0U;
    }

    if ((heat_limit_ <= 0.0f) || (heat_margin < heat_need))
    {
        return 0U;
    }

    return 1U;
}

void Shoot::SendDmMotor(Motor_DM& motor)
{
    uint8_t data[8];

    Motor_DM::ClearTxFrame(data);
    motor.PackData(data);
    CAN_SendFrame(fric_bus_, motor.CAN_ID_Tx, 0U, data, motor.tx_len);
}

void Shoot::DjiMotorRxCallback(void* device, const CAN_Frame_t* frame)
{
    if ((device == nullptr) || (frame == nullptr))
    {
        return;
    }

    uint8_t data[8];
    CopyFrameData(frame, data);

    Motor_DJI* motor = static_cast<Motor_DJI*>(device);
    motor->RxFromCAN(data);
}

void Shoot::DjiMotorOfflineCallback(void* device)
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

void Shoot::DmMotorRxCallback(void* device, const CAN_Frame_t* frame)
{
    if ((device == nullptr) || (frame == nullptr))
    {
        return;
    }

    uint8_t data[8];
    CopyFrameData(frame, data);

    Motor_DM* motor = static_cast<Motor_DM*>(device);
    motor->RxFromCAN(data);
}

void Shoot::DmMotorOfflineCallback(void* device)
{
    if (device == nullptr)
    {
        return;
    }

    Motor_DM* motor = static_cast<Motor_DM*>(device);
    motor->SetZeroOutput();
}

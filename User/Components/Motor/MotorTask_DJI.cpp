/**
 * @file    MotorTask_DJI.cpp
 * @brief   DJI 电机基础组件实现文件。
 * @details
 * 本文件实现 DJI 电机组件的基础功能，包括：
 * 1. 参数初始化
 * 2. 反馈数据解析
 * 3. 多圈角度解算
 * 4. 位置环/速度环控制
 * 5. 掉线保护
 * 6. 控制帧打包
 *
 * 当前版本设计原则：
 * - 只保留基础电机能力
 * - 不在组件内部做反馈滤波
 * - 不在组件内部做输出平滑
 * - 不在组件内部做业务层模式切换
 * 如需滤波、前馈、特殊策略，请在上层 Service 或 App 层处理。
 *
 * @section usage 使用方法
 * 最常见的使用方式如下：
 * @code
 * Motor_DJI yaw_motor;
 * yaw_motor.Init(DJI_6020, 5, s_kp, s_ki, s_kd, a_kp, a_ki, a_kd);
 * yaw_motor.EnablePositionLoop(1);
 *
 * // 周期控制循环中：
 * yaw_motor.targetAngle = 30.0f;   // 单位：deg
 * yaw_motor.RxFromCAN(rx_data);    // 传入 8 字节反馈帧
 * yaw_motor.Handle();              // 运行位置环/速度环
 *
 * uint8_t tx_frame[8];
 * Motor_DJI::ClearTxFrame(tx_frame);   // 若你保留了该接口，则先清帧
 * yaw_motor.PackData(tx_frame);        // 写入当前电机对应的 2 字节槽位
 * @endcode
 *
 * @section units 关键量单位说明
 * - raw_angle：
 * 原始编码器值，单位：tick，一圈通常为 8192 tick。
 * - raw_speed：
 * 原始转速反馈值，单位：rpm (转子转速)。
 * - raw_current：
 * 原始电流反馈值，单位为驱动器内部原始量，不是 A。
 * - angle_deg / targetAngle / realAngle：
 * 单位为 deg (已换算为减速后输出轴物理角度)。
 * - speed_rpm / targetSpeed / realSpeed：
 * 单位为 rpm (已换算为减速后输出轴物理转速)。
 * - intensity：
 * 发送给 DJI 驱动器的控制原始值。
 * - torqueConst：
 * 经验缩放系数，单位近似为 N·m / raw_current_lsb。
 *
 * @section reduction 减速前后语义说明
 * - 为了保证串级 PID 控制器量纲统一，所有暴露给上层应用的角度和速度数据，
 * 均已通过 reductionRate 换算为**减速后的物理输出轴侧**数据。
 * - 对于 3508 / 2006：内部已除以对应减速比。
 * - 对于 6020：直驱电机 reductionRate = 1。
 */

#include "MotorTask_DJI.h"

#include "monitor_params.h"
#include <cstring>
#include "elog.h"

namespace
{
    /**
     * @brief DJI 编码器每个 tick 对应的机械角度
     * @details
     * 单圈编码器一圈为 8192 tick，因此：
     * 1 tick = 360 / 8192 deg
     */
    constexpr float kDjiAngleScaleDeg = 360.0f / 8192.0f;
    constexpr uint32_t kDjiEscFeedbackBaseId = 0x200U;
    constexpr uint32_t kDji6020FeedbackBaseId = 0x204U;
    constexpr uint32_t kDjiEscCmdIdLow = 0x200U;
    constexpr uint32_t kDjiEscCmdIdHigh = 0x1FFU;
    constexpr uint32_t kDji6020CmdIdLow = 0x1FFU;
    constexpr uint32_t kDji6020CmdIdHigh = 0x2FFU;

    void DjiCanRxCallback(void* device, const CAN_Frame_t* frame)
    {
        if ((device == nullptr) || (frame == nullptr))
        {
            return;
        }

        uint8_t data[8] = {0};
        const uint8_t len = (frame->dlc > 8U) ? 8U : frame->dlc;
        memcpy(data, frame->data, len);

        Motor_DJI* motor = static_cast<Motor_DJI*>(device);
        motor->RxFromCAN(data);
    }

    void DjiCanOfflineCallback(void* device)
    {
        if (device == nullptr)
        {
            return;
        }

        Motor_DJI* motor = static_cast<Motor_DJI*>(device);
        motor->targetSpeed = 0.0f;
        motor->targetAngle = motor->realAngle;
        motor->target.target_speed = motor->targetSpeed;
        motor->target.target_angle = motor->targetAngle;
        motor->SetZeroOutput();
    }
}  // namespace

void Motor_DJI::Init(const Motor_Para_t& para)
{
    assert(para.motor_id == DJI_3508 || para.motor_id == DJI_2006 || para.motor_id == DJI_6020);
    assert(1 <= para.motor_id && para.motor_id <= 8);

    motor_type = para.motor_type;
    motor_id = para.motor_id;
    can_type = para.can_type;

    LoadMotorTypeDefaults();

    if (para.reductionRate != 0.0f)
    {
        reductionRate = para.reductionRate;
    }
    if (para.torqueConst != 0.0f)
    {
        torqueConst = para.torqueConst;
    }

    reverse_direction = para.reverse_direction;

    enable_speedloop = para.enable_speedloop;
    enable_angleloop = para.enable_angleloop;

    speedPid.Init(para.speed_pid);
    anglePid.Init(para.angle_pid);

    speedPid.Set_Integral_Error(0.0f);
    anglePid.Set_Integral_Error(0.0f);

    SyncLegacyFields();

    RegisterCan(&can_device, can_type);
    RegisterMotor(this, can_type, GetFeedbackRxId(motor_type, motor_id));
}

void Motor_DJI::SetZeroOutput()
{
    intensity = 0;
}

void Motor_DJI::LoadMotorTypeDefaults()
{
    switch (motor_type)
    {
        case DJI_3508:
            /* 3508 精确物理减速比 */
            reductionRate = 3591.0f / 187.0f;
            /* 经验缩放系数：raw_current -> 估算扭矩 N·m */
            torqueConst = 0.00036621f;
            break;

        case DJI_2006:
            reductionRate = 36.0f;
            torqueConst = 0.00010986f;
            break;

        case DJI_6020:
            reductionRate = 1.0f;
            torqueConst = 0.0f;
            break;

        default:
            reductionRate = 1.0f;
            torqueConst = 0.0f;
            break;
    }
}

void Motor_DJI::UpdateAngle(uint16_t raw_angle)
{
    if (firstEnter != 0)
    {
        lastRead = static_cast<float>(raw_angle);
        /* 角度语义：减速后输出轴角度 */
        feedback.angle_deg = static_cast<float>(raw_angle) * kDjiAngleScaleDeg / reductionRate;
        targetAngle = feedback.angle_deg;
        target.target_angle = targetAngle;
        firstEnter = 0;
        return;
    }

    int16_t delta = static_cast<int16_t>(raw_angle - static_cast<uint16_t>(lastRead));

    if (delta > 4096)
    {
        delta -= 8192;
    }
    else if (delta < -4096)
    {
        delta += 8192;
    }

    feedback.angle_deg += static_cast<float>(delta) * kDjiAngleScaleDeg / reductionRate;
    lastRead = static_cast<float>(raw_angle);
}

void Motor_DJI::SyncLegacyFields()
{
    target.target_angle = targetAngle;
    target.target_speed = targetSpeed;
    realAngle = feedback.angle_deg;
    realSpeed = feedback.speed_rpm;
}

void Motor_DJI::CheckProtection()
{
    if (rx_timeout_cnt <= (MOTOR_LOST_TIMEOUT + 10U))
    {
        rx_timeout_cnt++;
    }

    if (rx_timeout_cnt > MOTOR_LOST_TIMEOUT)
    {
        is_safety_stop = 1U;
        intensity = 0;
        everRx = 0;
        firstEnter = 1;
        targetSpeed = 0.0f;
        targetAngle = feedback.angle_deg;
        target.target_speed = targetSpeed;
        target.target_angle = targetAngle;
        speedPid.Set_Integral_Error(0.0f);
        anglePid.Set_Integral_Error(0.0f);
    }
}

void Motor_DJI::RxFromCAN(uint8_t* data)
{
    const uint8_t was_offline = (everRx == 0);

    everRx = 1;
    rx_timeout_cnt = 0U;
    is_safety_stop = 0U;

    feedback.raw_angle = static_cast<uint16_t>((data[0] << 8) | data[1]);
    feedback.raw_speed = static_cast<int16_t>((data[2] << 8) | data[3]);
    feedback.raw_current = static_cast<int16_t>((data[4] << 8) | data[5]);
    feedback.temperature = data[6];

    if (reverse_direction)
    {
        feedback.raw_angle = 8191 - feedback.raw_angle;
        feedback.raw_speed *= -1;
        feedback.raw_current *= -1;
    }

    if (was_offline != 0U)
    {
        speedPid.Set_Integral_Error(0.0f);
        anglePid.Set_Integral_Error(0.0f);
        targetSpeed = 0.0f;
    }

    if (!use_ext_angle_feedback)
    {
        UpdateAngle(feedback.raw_angle);
    }

    if (!use_ext_speed_feedback)
    {
        /* 必须除以减速比，统一换算为物理侧输出轴速度，才能和位置环输出对齐 */
        feedback.speed_rpm = static_cast<float>(feedback.raw_speed) / reductionRate;
    }

    feedback.torque_current = static_cast<float>(feedback.raw_current) * torqueConst;

    SyncLegacyFields();
}

uint8_t Motor_DJI::RegisterCan(CAN_Device_t* can_device, CanType_e bus)
{
    if (can_device == nullptr)
    {
        return CAN_INVALID_INDEX;
    }

    memset(can_device, 0, sizeof(*can_device));
    can_device->bus = bus;
    can_device->rx_id = GetFeedbackRxId(motor_type, motor_id);
    can_device->tx_id = GetControlTxId(motor_type, motor_id);
    can_device->is_ext = 0U;
    can_device->device_ptr = this;
    can_device->rx_callback = DjiCanRxCallback;
    can_device->offline_callback = DjiCanOfflineCallback;
    can_device->offline_timeout_ms = MOTOR_LOST_TIMEOUT;

    return CAN_RegisterDevice(can_device);
}

void Motor_DJI::Handle()
{
    CheckProtection();

    if ((is_safety_stop != 0U) || (everRx == 0))
    {
        intensity = 0;
        return;
    }

    if (use_ext_angle_feedback)
    {
        float feedback_angle = Math_Constrain(ext_angle_feedback, 0.0f, 360.0f);
        feedback_angle = feedback_angle / 360.0f * 8191.0f;
        Math_Constrain(&feedback_angle, 0.0f, 8191.0f);

        UpdateAngle((uint16_t)feedback_angle);
    }

    if (use_ext_speed_feedback)
    {
        feedback.speed_rpm = ext_speed_feedback;
    }

    if (enable_angleloop)
    {
        if (!last_enable_angleloop)
        {
            // 防抽搐逻辑：开启位置环瞬间，将目标位置与当前实际位置对齐
            targetAngle = feedback.angle_deg;
            target.target_angle = targetAngle;
            anglePid.Set_Integral_Error(0.0f);
        }

        anglePid.Set_Target(targetAngle);
        anglePid.Set_Now(feedback.angle_deg);
        anglePid.TIM_Adjust_PeriodElapsedCallback();
        targetSpeed = anglePid.Get_Out();
    }
    last_enable_angleloop = enable_angleloop;

    float intensity_raw = 0.0f;
    if (enable_speedloop)
    {
        speedPid.Set_Target(targetSpeed + speed_compensate);
        speedPid.Set_Now(feedback.speed_rpm);
        speedPid.TIM_Adjust_PeriodElapsedCallback();

        intensity_raw = speedPid.Get_Out();
    }

    intensity_raw += intensity_compensate;

    float intensity_limit = motor_type == DJI_2006 ? 10000.0f : 16384.0f;
    Math_Constrain(&intensity_raw, -intensity_limit, intensity_limit);
    intensity = static_cast<int16_t>(intensity_raw);

    SyncLegacyFields();
}

void Motor_DJI::PackData(uint8_t* data)
{
    if ((motor_id < 1U) || (motor_id > 8U))
    {
        return;
    }

    const uint8_t index = (motor_id <= 4U) ? static_cast<uint8_t>((motor_id - 1U) * 2U) : static_cast<uint8_t>((motor_id - 5U) * 2U);

    int16_t intensity_use = reverse_direction ? -intensity : intensity;
    data[index] = static_cast<uint8_t>(intensity_use >> 8);
    data[index + 1U] = static_cast<uint8_t>(intensity_use);
}

uint32_t Motor_DJI::GetFeedbackRxId(MotorType_e type, uint16_t can_id)
{
    return ((type == DJI_6020) ? kDji6020FeedbackBaseId : kDjiEscFeedbackBaseId) + can_id;
}

uint32_t Motor_DJI::GetControlTxId(MotorType_e type, uint16_t can_id)
{
    if ((can_id < 1U) || (can_id > 8U))
    {
        return 0U;
    }

    if (type == DJI_6020)
    {
        return (can_id <= 4U) ? kDji6020CmdIdLow : kDji6020CmdIdHigh;
    }

    return (can_id <= 4U) ? kDjiEscCmdIdLow : kDjiEscCmdIdHigh;
}

Motor_DJI* Motor_DJI::motors[CAN_BUS_NUM][12] = {nullptr};
bool Motor_DJI::motor_exists[CAN_BUS_NUM][3] = {false};
bool Motor_DJI::motor_conflict = false;
uint8_t Motor_DJI::control_frames[CAN_BUS_NUM][3][8];
bool Motor_DJI::force_stop;

void Motor_DJI::Static_Init()
{
    static bool initialized = false;
    assert(!initialized);
    initialized = true;

    std::memset(motors, 0, sizeof(motors));
    std::memset(motor_exists, 0, sizeof(motor_exists));
    std::memset(control_frames, 0, sizeof(control_frames));
    motor_conflict = false;
    force_stop = true;
}

void Motor_DJI::Service_MotorControl()
{
    if (!force_stop)
    {
        MakeControlFrames();
    }
    else
    {
        std::memset(control_frames, 0, sizeof(control_frames));
    }

    SendControlFrames();
}

void Motor_DJI::MakeControlFrames()
{
    std::memset(control_frames, 0, sizeof(control_frames));

    for (size_t can_bus_i = 0; can_bus_i < CAN_BUS_NUM; can_bus_i++)
    {
        for (size_t frame_i = 0; frame_i < 3; frame_i++)
        {
            if (!motor_exists[can_bus_i][frame_i])
            {
                continue;
            }

            for (size_t motor_i = frame_i * 4; motor_i <= frame_i * 4 + 3; motor_i++)
            {
                auto *motor = motors[can_bus_i][motor_i];
                if (motor != nullptr)
                {
                    motor->PackData(control_frames[can_bus_i][frame_i]);
                }
            }
        }
    }
}

void Motor_DJI::SendControlFrames()
{
    constexpr uint16_t CONTROL_FRAME_ID[] = {0x200, 0x1FF, 0x2FF};

    for (size_t can_bus_i = 0; can_bus_i < CAN_BUS_NUM; can_bus_i++)
    {
        for (size_t frame_i = 0; frame_i < 3; frame_i++)
        {
            if (!motor_exists[can_bus_i][frame_i])
            {
                continue;
            }

            CAN_SendFrame((CanType_e)can_bus_i, CONTROL_FRAME_ID[frame_i], false, control_frames[can_bus_i][frame_i], 8);
        }
    }
}

void Motor_DJI::RegisterMotor(Motor_DJI* motor, CanType_e bus, uint16_t feedback_id)
{
    uint32_t motor_i = feedback_id - 0x201;
    assert(motor_i < 12);

    if (motors[bus][motor_i] != nullptr)
    {
        motor_conflict = true;
        elog_error("Motor_DJI", "Motor conflict: CAN%d, RxID=0x%x", (int)bus + 1, feedback_id);

        return;
    }

    motors[bus][motor_i] = motor;
    motor_exists[bus][motor_i / 4] = true;
}

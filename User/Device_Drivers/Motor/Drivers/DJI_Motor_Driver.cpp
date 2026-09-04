#include "DJI_Motor_Driver.h"

#include <cassert>
#include <cstring>
#include "CANTask.h"
#include "Motor_GlobalFlag.h"
#include "Driver_math.h"
#include "elog.h"
#include "IRQ.h"
#include "Debug_Config.h"

#pragma region DJI Motor Traits

// torque_const = intensity最大值对应的电流(A) * 转矩常数(N·m/A) / intensity最大值

constexpr Motor_Trait_t DJI_3508_TRAIT = {
    .name = "DJI 3508",
    .torque_const = 20.0f * 0.3f / 19.2f / 16384.0f,
    .intensity_limit = 16384.0f,
    .torque_limit = 20.0f * 0.3f / 19.2f,
    .raw_encoder_angle_min = 0.0f,
    .raw_encoder_angle_max = 360.0f
};

constexpr Motor_Trait_t DJI_6020_TRAIT = {
    .name = "DJI 6020 (Voltage)",
    .torque_const = 3.0f * 0.741f / 25000.0f,
    .intensity_limit = 25000.0f,
    .torque_limit = 3.0f * 0.741f,
    .raw_encoder_angle_min = 0.0f,
    .raw_encoder_angle_max = 360.0f
};

constexpr Motor_Trait_t DJI_6020_CURRENT_TRAIT = {
    .name = "DJI 6020 (Current)",
    .torque_const = 3.0f * 0.741f / 16384.0f,
    .intensity_limit = 16384.0f,
    .torque_limit = 3.0f * 0.741f,
    .raw_encoder_angle_min = 0.0f,
    .raw_encoder_angle_max = 360.0f
};

constexpr Motor_Trait_t DJI_2006_TRAIT = {
    .name = "DJI 2006",
    .torque_const = 10.0f * 0.18f / 36.0f / 10000.0f,
    .intensity_limit = 10000.0f,
    .torque_limit = 10.0f * 0.18f / 36.0f,
    .raw_encoder_angle_min = 0.0f,
    .raw_encoder_angle_max = 360.0f
};

#pragma endregion

void DJI_Motor_Driver::Init(const DJI_Motor_Para_t& para, uint32_t control_type, bool reverse)
{
    assert(para.motor_type != DJI_Motor_Type::None);
    assert(1 <= para.motor_id && para.motor_id <= 8);
    bool is_6020 = para.motor_type == DJI_Motor_Type::DJI_6020 || para.motor_type == DJI_Motor_Type::DJI_6020_Current;
    assert(!is_6020 || para.motor_id <= 7);
    assert(control_type == MOTOR_INTENSITY_CONTROL);

    this->para = para;
    this->reverse = reverse;

    // 添加到全局电机数组
    assert(static_initialized);
    uint32_t motor_i = GetMotorIndex();
    auto& motor_ptr = motors[(uint32_t)para.can_type][motor_i];
    frame_enabled[(uint32_t)para.can_type][motor_i / 4] = true;

    // 检查电机ID冲突
    bool is_6020_conflict = false;
    if (is_6020)
    {
        uint32_t other_i = 4 <= motor_i && motor_i <= 11 ? motor_i + 8 : motor_i - 8;
        is_6020_conflict = motors[(uint32_t)para.can_type][other_i] != nullptr;
    }
    if (motor_ptr != nullptr || is_6020_conflict)
    {
        motor_conflict_flag = true;
        const char* motor1 = motor_ptr->name ?: "(unnamed)";
        const char* motor2 = motor_ptr->name ?: "(unnamed)";
        elog_error("DJI_Motor", "DJI Motor conflict at: CAN_%d, RxID=0x%x, motor1: %s, motor2: %s", (int)para.can_type + 1, (int)GetFeedbackID(), motor1, motor2);

#ifdef USE_STRICT_CHECK
        assert(false);
#endif
    }
    motor_ptr = this;

    // 注册CAN设备
    can_device = {
        .enable = true,
        .bus = para.can_type,
        .rx_id = GetFeedbackID(),
        .tx_id = 0,
        .is_ext = false,
        .device_ptr = this,
        .rx_callback = CAN_RxCallback_Wrapper,
        .offline_callback = nullptr,
        .offline_timeout_ms = 100
    };
    CAN_RegisterDevice(&can_device);

    feedback.online = false;
}

void DJI_Motor_Driver::UpdateFeedback()
{
    TASK_CRITICAL
    {
        feedback.online = can_device.online && ever_rx;

        float direction_k = reverse ? -1.0f : 1.0f;
        feedback.raw_encoder_angle = feedback.encoder_angle = (float)feedback_raw.angle / 8191.0f * 360.0f * direction_k;
        feedback.encoder_speed = feedback_raw.speed * direction_k;
        feedback.intensity = feedback_raw.moment * direction_k;
    }
}

const MotorDriver_Feedback_t& DJI_Motor_Driver::GetDriverFeedback()
{
    return feedback;
}

void DJI_Motor_Driver::StopControl()
{
    intensity_use = 0;
}

const Motor_Trait_t& DJI_Motor_Driver::GetMotorTrait() const
{
    switch (para.motor_type)
    {
        case DJI_Motor_Type::DJI_3508:
            return DJI_3508_TRAIT;

        case DJI_Motor_Type::DJI_6020:
            return DJI_6020_TRAIT;

        case DJI_Motor_Type::DJI_6020_Current:
            return DJI_6020_CURRENT_TRAIT;

        case DJI_Motor_Type::DJI_2006:
            return DJI_2006_TRAIT;

        default:
            assert(false);
    }
}

void DJI_Motor_Driver::SetIntensity(float intensity_val)
{
    float intensity_limit = GetMotorTrait().intensity_limit;
    Math_Constrain(&intensity_val, -intensity_limit, intensity_limit);
    intensity_use = (int16_t)intensity_val;

    if (reverse)
        intensity_use *= -1;
}

float DJI_Motor_Driver::GetIntensity() const
{
    return reverse ? -intensity_use : intensity_use;
}

uint16_t DJI_Motor_Driver::GetFeedbackID() const
{
    bool is_6020 = para.motor_type == DJI_Motor_Type::DJI_6020 || para.motor_type == DJI_Motor_Type::DJI_6020_Current;
    uint16_t feedback_id_base = is_6020 ? 0x204 : 0x200;
    return feedback_id_base + para.motor_id;
}

uint32_t DJI_Motor_Driver::GetMotorIndex() const
{
    uint32_t motor_index_base;
    switch (para.motor_type)
    {
        case DJI_Motor_Type::DJI_3508:
        case DJI_Motor_Type::DJI_2006:
            motor_index_base = 0;
            break;

        case DJI_Motor_Type::DJI_6020:
            motor_index_base = 4;
            break;

        case DJI_Motor_Type::DJI_6020_Current:
            motor_index_base = 12;
            break;

        default:
            assert(false);
    }
    return motor_index_base + para.motor_id - 1;
}

void DJI_Motor_Driver::CAN_RxCallback(const CAN_Frame_t* frame)
{
    if (!(frame->dlc == 8 && !frame->is_ext))
        return;

    TASK_CRITICAL
    {
        std::memcpy(&feedback_raw, frame->data, 8);
        ever_rx = true;
    }
}

void DJI_Motor_Driver::CAN_RxCallback_Wrapper(void* context, const CAN_Frame_t* frame)
{
    DJI_Motor_Driver* self = (DJI_Motor_Driver*)context;
    self->CAN_RxCallback(frame);
}

void DJI_Motor_Driver::Static_Init()
{
    assert(!static_initialized);

    std::memset(&motors, 0, sizeof(motors));
    std::memset(&control_frames, 0, sizeof(control_frames));
    std::memset(&frame_enabled, 0, sizeof(frame_enabled));
    motor_conflict_flag = false;

    static_initialized = true;
}

void DJI_Motor_Driver::Static_Service()
{
    assert(static_initialized);

    if (!Global_MotorEnabled())
    {
        std::memset(&control_frames, 0, sizeof(control_frames));
    }
    else
    {
        Static_Make_ControlFrames();
    }

    Static_Send_ControlFrames();
}

void DJI_Motor_Driver::Static_Make_ControlFrames()
{
    std::memset(&control_frames, 0, sizeof(control_frames));

    for (uint32_t can_i = 0; can_i < CAN_BUS_NUM; can_i++)
    {
        for (uint32_t frame_i = 0; frame_i < 5; frame_i++)
        {
            if (!frame_enabled[can_i][frame_i])
                continue;

            uint8_t* frame = control_frames[can_i][frame_i];
            for (uint32_t motor_i = frame_i * 4; motor_i <= frame_i * 4 + 3; motor_i++)
            {
                const auto* motor = motors[can_i][motor_i];
                if (motor == nullptr)
                    continue;

                uint16_t intensity = motor->intensity_use;
                uint32_t motor_slot = motor_i % 4;
                frame[motor_slot * 2] = (uint8_t)(intensity >> 8);
                frame[motor_slot * 2 + 1] = (uint8_t)intensity;
            }
        }
    }
}

void DJI_Motor_Driver::Static_Send_ControlFrames()
{
    constexpr uint16_t DJI_CONTROL_FRAME_ID[] = {0x200, 0x1FF, 0x2FF, 0x1FE, 0X2FE};
    for (uint32_t can_i = 0; can_i < CAN_BUS_NUM; can_i++)
    {
        for (uint32_t frame_i = 0; frame_i < 5; frame_i++)
        {
            if (!frame_enabled[can_i][frame_i])
                continue;

            CAN_SendFrame((CanType_e)can_i, DJI_CONTROL_FRAME_ID[frame_i], false, control_frames[can_i][frame_i], 8);
        }
    }
}

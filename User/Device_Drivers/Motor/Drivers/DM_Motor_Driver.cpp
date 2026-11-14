#include "DM_Motor_Driver.h"

#include <cassert>
#include <cmath>
#include <cstring>
#include "cmsis_os2.h"
#include "elog.h"
#include "Motor_Config.h"
#include "Debug_Config.h"
#include "IRQ.h"
#include "Motor_GlobalFlag.h"
#include "MotorTask.h"

constexpr uint8_t DM_CMD_CLEAR_ERROR[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
constexpr uint8_t DM_CMD_ENABLE[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
constexpr uint8_t DM_CMD_DISABLE[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
constexpr uint8_t DM_CMD_SAVE_ZEROPOS[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};

const char* DM_ERROR_REASON[] = {
    nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
    "over voltage",           // 8
    "under voltage",          // 9
    "over current",           // A
    "MOS over temperature",   // B
    "coil over temperature",  // C
    "loss of communication",  // D
    "overloaded",             // E
};

void DM_Motor_Driver::Init(const DM_Motor_Para_t& para, uint32_t control_type, bool reverse, uint32_t control_duration)
{
    assert(static_initialized);

    assert(para.master_id != para.can_id);
    assert(control_type <= static_cast<uint32_t>(DM_Motor_Mode::PSI));
    assert(control_duration > 0);
    assert(std::isfinite(para.PMAX) && para.PMAX > 0.0f);
    assert(std::isfinite(para.VMAX) && para.VMAX > 0.0f);
    assert(std::isfinite(para.TMAX) && para.TMAX > 0.0f);

    this->para = para;
    this->mode = (DM_Motor_Mode)control_type;
    this->reverse = reverse;
    this->control_duration = control_duration;

    // 注册CAN设备
    can_device = {
        .enable = true,
        .bus = para.can_type,
        .rx_id = para.master_id,
        .tx_id = GetTxID(),
        .is_ext = false,
        .device_ptr = this,
        .rx_callback = CAN_RxCallback_Wrapper,
        .offline_timeout_ms = 100
    };
    // 经典/FD 使用同一注册路径，角色只用于 CANBus 准入检查。
    if (CAN_RegisterDeviceEx(&can_device, CAN_DEVICE_ROLE_DM) == CAN_INVALID_INDEX)
    {
        elog_error("DM", "CAN registration failed");
        Error_Handler();
        return;
    }

    // 设置电机特性参数
    motor_trait = {
        .name = "DM Motor",
        .torque_const = 1.0f,
        .intensity_limit = para.TMAX,
        .torque_limit = para.TMAX,
        .raw_encoder_angle_min = -para.PMAX / (2.0f * PI) * 360.0f,  // rad -> deg
        .raw_encoder_angle_max = para.PMAX / (2.0f * PI) * 360.0f    // rad -> deg
    };

    if (reverse)
    {
        float min_ = motor_trait.raw_encoder_angle_min, max_ = motor_trait.raw_encoder_angle_max;
        motor_trait.raw_encoder_angle_min = -max_;
        motor_trait.raw_encoder_angle_max = -min_;
    }

    // 添加到全局电机数组
    assert(motors_n < DM_MOTOR_MAX_N);
    motors[motors_n++] = this;

    // 检查电机冲突
    for (size_t i = 0; i < motors_n - 1; i++)
    {
        auto& motor1 = *motors[i];
        if (motor1.para.can_type != para.can_type)
            continue;

        int m1 = motor1.para.master_id, m2 = para.master_id;
        int c1 = motor1.para.can_id, c2 = para.can_id;
        if (m1 == m2 || m1 == c2 || c1 == m2 || c1 == c2)
        {
            auto* name1 = motor1.name ?: "(unnamed)";
            auto* name2 = name ?: "(unnamed)";
            elog_error("DM_Motor", "Motor conflict at: CAN_%d, %s(master_id=0x%x, can_id=0x%x), %s(master_id=0x%x, can_id=0x%x)", (int)para.can_type + 1, name1, m1, c1, name2, m2, c2);

#ifdef USE_STRICT_CHECK
            assert(false);
#endif
        }
    }
}

void DM_Motor_Driver::UpdateFeedback()
{
    if (error_report_cd > 0)
        error_report_cd--;

    // 解析帧格式
    uint8_t err;
    uint16_t pos_tmp, vel_tmp, tor_tmp;
    TASK_CRITICAL
    {
        feedback.online = can_device.online;
        err = feedback_raw.err;
        pos_tmp = feedback_raw.pos;
        vel_tmp = feedback_raw.vel_H << 4 | feedback_raw.vel_L4;
        tor_tmp = feedback_raw.tor_H << 8 | feedback_raw.tor_L;
    }

    if (!feedback.online)
        return;

    // 错误状态检测&自动恢复
    bool is_normal_state = err == 0 || err == 1;  // 0-失能, 1-使能, 其余-错误
    if (!is_normal_state)
    {
        feedback.online = false;

        // 日志汇报错误
        if (error_report_cd == 0)
        {
            const char* name = this->name ?: "(unnamed)";

            const char* reason = nullptr;
            if (err < sizeof(DM_ERROR_REASON) / sizeof(DM_ERROR_REASON[0]))
                reason = DM_ERROR_REASON[err];
            reason = reason ?: "unknown";

            elog_error("DM_Motor", "Motor %s reported error state: ERR=%X (%s)", name, (int)err, reason);

            error_report_cd = 1000;
        }
    }

    // 转换数据格式
    pos_rad = uint_to_float(pos_tmp, -para.PMAX, para.PMAX, 16);
    feedback.raw_encoder_angle = pos_rad / (2.0f * PI) * 360.0f;                   // rad -> deg
    feedback.encoder_angle = Math_Wrap_Angle_Deg_360(feedback.raw_encoder_angle);  // -> deg [0, 360)

    float vel_rad_s = uint_to_float(vel_tmp, -para.VMAX, para.VMAX, 12);
    feedback.encoder_speed = vel_rad_s / (2.0f * PI) * 60.0f;  // rad/s -> rpm

    float tor = uint_to_float(tor_tmp, -para.TMAX, para.TMAX, 12);
    feedback.intensity = tor;  // N·m

    // 处理反向
    if (reverse)
    {
        feedback.encoder_angle *= -1;
        feedback.raw_encoder_angle *= -1;
        feedback.encoder_speed *= -1;
        feedback.intensity *= -1;
        pos_rad *= -1;
    }
}

void DM_Motor_Driver::StopControl()
{
    TASK_CRITICAL
    {
        enabled = false;
        control_frame_size = 0;
        ++control_frame_revision;
        enable_frame_cd = 0;
    }
}

void DM_Motor_Driver::Control()
{
    TASK_CRITICAL
    {
        // MIT 命令校验失败时，Motor 随后的 Control() 调用仍保持失能。
        enabled = (mode != DM_Motor_Mode::MIT && mode != DM_Motor_Mode::MIT_Intensity) ||
                  control_command_valid;
    }
}

const Motor_Trait_t& DM_Motor_Driver::GetMotorTrait() const
{
    return motor_trait;
}

void DM_Motor_Driver::SetIntensity(float intensity)
{
    assert(mode == DM_Motor_Mode::MIT_Intensity);

    Math_Constrain(&intensity, -motor_trait.intensity_limit, motor_trait.intensity_limit);
    Pack_MIT(0, 0, 0, 0, intensity);

    intensity_set = intensity;
}

float DM_Motor_Driver::GetIntensity() const
{
    assert(mode == DM_Motor_Mode::MIT_Intensity);

    return intensity_set;
}

void DM_Motor_Driver::Pack_MIT(float kp, float kd, float p_des, float v_des, float t_ff)
{
    assert(mode == DM_Motor_Mode::MIT || mode == DM_Motor_Mode::MIT_Intensity);

    // 先验证运行期输入，再做浮点转整数，避免 NaN/Inf 导致未定义行为。
    const bool valid = std::isfinite(kp) && kp >= 0.0f && kp <= 500.0f &&
                       std::isfinite(kd) && kd >= 0.0f && kd <= 5.0f &&
                       std::isfinite(p_des) && std::isfinite(v_des) && std::isfinite(t_ff) &&
                       std::isfinite(para.PMAX) && para.PMAX > 0.0f &&
                       std::isfinite(para.VMAX) && para.VMAX > 0.0f &&
                       std::isfinite(para.TMAX) && para.TMAX > 0.0f;
    TASK_CRITICAL
    {
        control_command_valid = valid;
    }
    if (!valid)
    {
        StopControl();
        const uint32_t now_ms = osKernelGetTickCount();
        if (!command_error_reported || now_ms - last_command_error_report_time_ms >= 1000U)
        {
            elog_warn("DM_Motor", "Motor %s rejected invalid MIT command or range", name ?: "(unnamed)");
            command_error_reported = true;
            last_command_error_report_time_ms = now_ms;
        }
        return;
    }

    // 失能期间也准备新命令；恢复时不能先用固件上次残留的旧目标使能。

    if (reverse)
    {
        p_des *= -1;
        v_des *= -1;
        t_ff *= -1;
    }

    uint16_t p_des_tmp = float_to_uint(p_des, -para.PMAX, para.PMAX, 16);
    uint16_t v_des_tmp = float_to_uint(v_des, -para.VMAX, para.VMAX, 12);
    uint16_t t_ff_tmp = float_to_uint(t_ff, -para.TMAX, para.TMAX, 12);
    uint16_t kp_tmp = float_to_uint(kp, 0.0f, 500.0f, 12);
    uint16_t kd_tmp = float_to_uint(kd, 0.0f, 5.0f, 12);

    TASK_CRITICAL
    {
        auto* frame = (DM_Motor_MITControl_t*)&control_frame;
        frame->p_des = p_des_tmp;
        frame->v_des_L4 = v_des_tmp;
        frame->v_des_H = v_des_tmp >> 4;
        frame->t_ff_L = t_ff_tmp;
        frame->t_ff_H = t_ff_tmp >> 8;
        frame->kp_L = kp_tmp;
        frame->kp_H = kp_tmp >> 8;
        frame->kd_L4 = kd_tmp;
        frame->kd_H = kd_tmp >> 4;

        control_frame_size = 8;
        ++control_frame_revision;
    }
}

const MotorDriver_Feedback_t& DM_Motor_Driver::GetDriverFeedback() const
{
    return feedback;
}

uint16_t DM_Motor_Driver::GetTxID() const
{
    constexpr uint16_t TX_IDs[] = {0, 0, 0x100, 0x200, 0x300};
    uint16_t tx_id_base = TX_IDs[(uint32_t)mode];
    return tx_id_base + para.can_id;
}

bool DM_Motor_Driver::SendControlFrame(const uint8_t* data, size_t size)
{
    return size <= 8 && CAN_TrySendDevice(&can_device, data, static_cast<uint8_t>(size));
}

void DM_Motor_Driver::Service()
{
    if (g_motor_control_cycle % control_duration != 0)
        return;

    uint8_t pending[8]{};
    size_t pending_size = 0;
    uint32_t revision = 0;
    bool working = false, send_enable = false;
#ifdef ENABLE_DM_MOTOR_AUTO_RECOVER
    bool clear_error = false;
#endif
    // 只快照共享状态。获取互斥锁、HAL 发送均在临界区外，避免 RTOS 上下文违规。
    TASK_CRITICAL
    {
        working = enabled && can_device.online && !motor_error_state && Global_MotorEnabled();
        if (working)
        {
            pending_size = control_frame_size;
            memcpy(pending, control_frame, pending_size);
            revision = control_frame_revision;
            if (enable_frame_cd > 0)
                --enable_frame_cd;
            send_enable = enable_frame_cd == 0;
        }
#ifdef ENABLE_DM_MOTOR_AUTO_RECOVER
        clear_error = motor_error_state;
#endif
    }
    if (working)
    {
        if (pending_size && Global_MotorEnabled() && SendControlFrame(pending, pending_size))
        {
            // 若其他任务已写入新目标，不能清除新帧；失败则保留待发帧供下轮重试。
            TASK_CRITICAL
            {
                if (control_frame_revision == revision)
                    control_frame_size = 0;
            }
        }
        if (send_enable && Global_MotorEnabled() && SendControlFrame(DM_CMD_ENABLE, 8))
        {
            TASK_CRITICAL
            {
                if (enabled)
                    enable_frame_cd = DM_ENABLE_FRAME_DURATION;
            }
        }
    }
    if (!working || !Global_MotorEnabled())
    {
        // 失能与清错每周期重试，无需推进状态。
        SendControlFrame(DM_CMD_DISABLE, 8);
    }
#ifdef ENABLE_DM_MOTOR_AUTO_RECOVER
    if (clear_error)
        SendControlFrame(DM_CMD_CLEAR_ERROR, 8);
#endif
}

void DM_Motor_Driver::CAN_RxCallback(const CAN_Frame_t* frame)
{
    if (!(frame->dlc == 8 && !frame->is_ext))
        return;

    const uint32_t now_ms = osKernelGetTickCount();
    TASK_CRITICAL
    {
        std::memcpy(&feedback_raw, frame->data, 8);
        ever_rx = true;
        last_feedback_time_ms = now_ms;

        motor_error_state = feedback_raw.err != 0 && feedback_raw.err != 1;
    }
}

void DM_Motor_Driver::CAN_RxCallback_Wrapper(void* context, const CAN_Frame_t* frame)
{
    auto* self = (DM_Motor_Driver*)context;
    self->CAN_RxCallback(frame);
}

int DM_Motor_Driver::float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    if (x_float < x_min)
        x_float = x_min;
    if (x_float > x_max)
        x_float = x_max;

    float span = x_max - x_min;
    float offset = x_min;
    return (int)((x_float - offset) * (float)((1 << bits) - 1) / span);
}

float DM_Motor_Driver::uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return (float)x_int * span / (float)((1 << bits) - 1) + offset;
}

void DM_Motor_Driver::Static_Init()
{
    assert(!static_initialized);

    std::memset(&motors, 0, sizeof(motors));
    motors_n = 0;
    motor_conflict_flag = false;

    static_initialized = true;
}

void DM_Motor_Driver::Static_Service()
{
    assert(static_initialized);

    for (size_t i = 0; i < motors_n; i++)
    {
        motors[i]->Service();
    }
}

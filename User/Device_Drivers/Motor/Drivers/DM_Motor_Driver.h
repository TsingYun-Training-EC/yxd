#ifndef DM_MOTOR_DRIVER_H
#define DM_MOTOR_DRIVER_H

#include "Motor_Data.h"
#include "Motor_Para.h"
#include "CANTask.h"
#include "BigEndian.h"
#include "Motor_Config.h"

/**
 * @brief DM电机反馈帧格式
 */
struct __packed DM_Motor_Feedback_t
{
    uint8_t id : 4;
    uint8_t err : 4;
    BigEndian<uint16_t> pos;
    uint8_t vel_H;
    uint8_t tor_H : 4;
    uint8_t vel_L4 : 4;
    uint8_t tor_L;
    uint8_t t_mos;
    uint8_t t_rotor;
};

/**
 * @brief DM电机MIT控制帧格式
 */
struct __packed DM_Motor_MITControl_t
{
    BigEndian<uint16_t> p_des;
    uint8_t v_des_H;
    uint8_t kp_H : 4;
    uint8_t v_des_L4 : 4;
    uint8_t kp_L;
    uint8_t kd_H;
    uint8_t t_ff_H : 4;
    uint8_t kd_L4 : 4;
    uint8_t t_ff_L;
};

/**
 * @brief DM电机驱动
 */
class DM_Motor_Driver
{
public:
    DM_Motor_Mode mode{};
    DM_Motor_Para_t para{};
    bool reverse = false;

    const char* name = nullptr;

    DM_Motor_Feedback_t feedback_raw{};
    MotorDriver_Feedback_t feedback{};

    Motor_Trait_t motor_trait{};

    bool ever_rx = false;
    bool enabled = false;
    uint32_t last_feedback_time_ms = 0;  // 最近处理合法 CAN 反馈帧的系统时间，单位 ms。

    float pos_rad = 0.0f;

private:
    CAN_Device_t can_device{};

    uint8_t control_frame[8]{};
    size_t control_frame_size = 0;
    uint32_t control_frame_revision = 0;  // 防止发送完成时清除更新的目标

    uint32_t enable_frame_cd = 0;
    uint32_t error_report_cd = 0;

    float intensity_set = 0.0f;

    bool motor_error_state = false;
    bool control_command_valid = false;  // 非法命令不能被随后调用的 Control() 重新使能。
    bool command_error_reported = false;
    uint32_t last_command_error_report_time_ms = 0;

    uint32_t control_duration = 1;

public:
    using Para_t = DM_Motor_Para_t;

public:
    void Init(const DM_Motor_Para_t& para, uint32_t control_type, bool reverse, uint32_t control_duration);

    void UpdateFeedback();

    void StopControl();

    void Control();

    const Motor_Trait_t& GetMotorTrait() const;

    void SetIntensity(float intensity);

    float GetIntensity() const;

    void Pack_MIT(float kp, float kd, float p_des, float v_des, float t_ff);

    const MotorDriver_Feedback_t& GetDriverFeedback() const;

private:
    uint16_t GetTxID() const;

    bool SendControlFrame(const uint8_t* data, size_t size);

    void Service();

    void CAN_RxCallback(const CAN_Frame_t* frame);

    static void CAN_RxCallback_Wrapper(void* context, const CAN_Frame_t* frame);

    static int float_to_uint(float x_float, float x_min, float x_max, int bits);

    static float uint_to_float(int x_int, float x_min, float x_max, int bits);

#pragma region Static Service

public:
    inline static DM_Motor_Driver* motors[DM_MOTOR_MAX_N]{};
    inline static size_t motors_n = 0;
    inline static bool motor_conflict_flag = false;

    inline static bool static_initialized = false;

    static void Static_Init();

    static void Static_Service();

#pragma endregion
};

#endif  // DM_MOTOR_DRIVER_H

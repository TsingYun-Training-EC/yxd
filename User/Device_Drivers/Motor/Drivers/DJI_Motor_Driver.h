#ifndef DJI_MOTOR_DRIVER_H
#define DJI_MOTOR_DRIVER_H

#include "Motor_Para.h"
#include "Motor_Data.h"
#include "CANTask.h"
#include "BigEndian.h"

struct __packed DJI_Motor_Feedback_t
{
    BigEndian<uint16_t> angle;
    BigEndian<int16_t> speed;
    BigEndian<int16_t> moment;
    uint8_t temperature;
    uint8_t reserved;
};

class DJI_Motor_Driver
{
public:
    int16_t intensity_use = 0;
    bool reverse = false;

    DJI_Motor_Feedback_t feedback_raw{};

    const char* name = nullptr;

private:
    DJI_Motor_Para_t para;
    MotorDriver_Feedback_t feedback{};
    CAN_Device_t can_device{};
    bool ever_rx = false;

    float torque_const = 0.0f;
    float intensity_limit = 0.0f;

public:
    using Para_t = DJI_Motor_Para_t;

public:
    void Init(const DJI_Motor_Para_t& para, uint32_t control_type, bool reverse);

    void UpdateFeedback();

    const MotorDriver_Feedback_t& GetDriverFeedback();

    static void Control()
    {
    }

    void StopControl();

    const Motor_Trait_t& GetMotorTrait() const;

    void SetIntensity(float intensity_val);

    float GetIntensity() const;

private:
    uint16_t GetFeedbackID() const;

    uint32_t GetMotorIndex() const;

    void CAN_RxCallback(const CAN_Frame_t* frame);

    static void CAN_RxCallback_Wrapper(void* context, const CAN_Frame_t* frame);

#pragma region Static Service

public:
    inline static DJI_Motor_Driver* motors[CAN_BUS_NUM][20];
    inline static bool frame_enabled[CAN_BUS_NUM][5];
    inline static uint8_t control_frames[CAN_BUS_NUM][5][8];
    inline static bool motor_conflict_flag = false;

    inline static bool static_initialized = false;

    static void Static_Init();

    static void Static_Service();

private:
    static void Static_Make_ControlFrames();
    static void Static_Send_ControlFrames();

#pragma endregion
};

#endif  // DJI_MOTOR_DRIVER_H

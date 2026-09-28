#ifndef MOTOR_DATA_H
#define MOTOR_DATA_H

#include <cstdint>

#pragma region Motor Feedback

/**
 * @brief 电机驱动层反馈数据
 */
struct MotorDriver_Feedback_t
{
    bool online;              // 是否在线
    float encoder_angle;      // 编码器角度 (deg, 0~360)
    float encoder_speed;      // 转速 (rpm)
    float intensity;          // 实际力矩 (原始值)
    float raw_encoder_angle;  // 编码器多圈角度 (deg, 多圈, 范围由电机决定)
};

/**
 * @brief 电机反馈数据
 */
struct Motor_Feedback_t
{
    bool online;          // 是否在线
    float encoder_angle;  // 编码器角度 (deg, 0~360, 减速前, 考虑零点)
    float encoder_speed;  // 编码器速度 (rpm, 减速前)
    float angle;          // 真实角度 (deg, 多圈, 滤波后)
    float speed;          // 真实速度 (rpm, 滤波后)
    float intensity;      // 实际力矩 (原始值)
    float torque;         // 实际力矩 (N·m)

    /**
     * @brief 编码器多圈角度 (deg, 减速前, 多圈)
     * @details 具体范围由电机决定
     * @details DJI电机: [0, 360)+零点偏移, 与encoder_angle相同
     * @details DM电机: [-PMAX, PMAX]+零点偏移 (换算为角度制)
     * @attention 注: 即使电机位置不变，电机重新上电后该值也可能变化
     */
    float raw_encoder_angle;
};

#pragma endregion

#pragma region Control Target

/**
 * @brief PID控制目标
 */
struct PID_Controller_Target_t
{
    float speed = 0.0f;              // 目标速度 (rpm)
    float angle = 0.0f;              // 目标角度 (deg, 多圈)
    bool enable_angle_loop = false;  // 是否启用角度环
    float torque_ff = 0.0f;          // 前馈力矩 (N·m)
    float speed_ff = 0.0f;           // 前馈速度 (rpm)
};

struct MIT_Controller_Target_t
{
    float speed = 0.0f;      // 目标速度 (rpm)
    float angle = 0.0f;      // 目标角度 (deg, 多圈)
    float torque_ff = 0.0f;  // 前馈力矩 (N·m)
};

/**
 * @brief 力矩控制目标
 */
struct Torque_Controller_Target_t
{
private:
    float intensity = 0.0f;
    float torque_const = 0.0f;

public:
    /**
     * @brief 设置输出力矩 (N·m)
     * @param torque 输出力矩 (N·m)
     */
    void SetTorque(float torque);

    /**
     * @brief 获取当前设置的输出力矩 (N·m)
     * @return 输出力矩 (N·m)
     */
    float GetTorque() const;

    /**
     * @brief 设置输出值 (原始值)
     * @param intensity 输出值 (原始值)
     */
    void SetIntensity(float intensity);

    /**
     * @brief 获取当前设置的输出值 (原始值)
     * @return 输出值 (原始值)
     */
    float GetIntensity() const;

private:
    Torque_Controller_Target_t()
    {
    }

    template<typename TDriver>
    friend class Torque_Controller;
};

/**
 * @brief 电机滑模控制器目标
 */
struct SMC_Controller_Target_t
{
    float speed = 0.0f;               // 目标速度 (rpm)
    float angle = 0.0f;               // 目标角度 (deg，多圈)
    bool enable_angle_loop = true;    // 是否启用角度环
    float torque_ff = 0.0f;           // 前馈力矩 (N·m)
    float acc = 0.0f;                 // 目标加速度 (deg/s^2)
    bool use_target_vel_acc = false;  // 是否使用目标速度/加速度
};

#pragma endregion

#pragma region Control Mode

constexpr uint32_t MOTOR_INTENSITY_CONTROL = 0;  // 纯力矩控制类型 (用于control_type参数)

/**
 * @brief DM电机工作模式
 */
enum class DM_Motor_Mode
{
    MIT_Intensity = MOTOR_INTENSITY_CONTROL,  // MIT模式 (纯力矩使用)
    MIT = 1,                                  // MIT模式
    Pos = 2,                                  // 位置速度模式
    Vel = 3,                                  // 速度模式
    PSI = 4                                   // 力位混控模式
};

#pragma endregion

#endif  // MOTOR_DATA_H

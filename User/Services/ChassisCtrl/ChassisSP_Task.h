#ifndef CHASSISSP_TASK_H
#define CHASSISSP_TASK_H

#include <stdint.h>

#include "CANTask.h"
#include "MotorTask_DJI.h"
#include "PIDTask.h"

/**
 * @file ChassisSP_Task.h
 * @brief 四轮底盘速度控制器（适配全向轮/麦克纳姆轮运动学）。
 */

/**
 * @brief 底盘控制模式。
 */
typedef enum
{
    CHASSIS_MODE_STOP = 0, /**< 输出零指令，电机保持停转状态。 */
    CHASSIS_MODE_FOLLOW,   /**< 通过 PID 跟随航向角参考，平移指令仍可用。 */
    CHASSIS_MODE_SPIN,     /**< 按目标/默认角速度持续小陀螺旋转，同时允许平移。 */
    CHASSIS_MODE_DEBUG,    /**< 直接使用目标 (vx, vy, wz)，不经过跟随/旋转逻辑。 */
} Chassis_Mode_e;

typedef struct
{
    uint8_t fl_online;
    uint8_t fr_online;
    uint8_t bl_online;
    uint8_t br_online;

    int16_t fl_intensity;
    int16_t fr_intensity;
    int16_t bl_intensity;
    int16_t br_intensity;

    float fl_target_rpm;
    float fr_target_rpm;
    float bl_target_rpm;
    float br_target_rpm;

    float fl_real_rpm;
    float fr_real_rpm;
    float bl_real_rpm;
    float br_real_rpm;
} ChassisDebugSnapshot_t;

/**
 * @brief 面向 4 个 DJI 轮电机的速度级底盘控制器。
 *
 * @details
 *  - 维护四个轮电机速度环控制。
 *  - 支持跟随模式、陀螺模式、调试直驱模式和停止模式。
 *  - 在轮速解算前执行平移/旋转限幅。
 *  - 根据轮反馈反解底盘速度估计值 (vx, vy, wz)。
 */
class Chassis_SP
{
public:
    /** @brief 全局单例对象。 */
    static Chassis_SP chassis_sp;

    /**
     * @brief 构造控制器对象并重置全部内部状态。
     */
    Chassis_SP();

    /**
     * @brief 初始化电机 PID 环、跟随 PID、CAN 注册及停止状态。
     */
    void Init();

    /**
     * @brief 运行一次控制周期。
     * @details
     * 在 RTOS 任务中周期调用（推荐 1 kHz）。
     */
    void Service();

    /**
     * @brief 设置底盘工作模式。
     * @param mode 目标控制模式。
     */
    void SetMode(Chassis_Mode_e mode);

    /**
     * @brief 设置目标平移与旋转速度。
     * @param vx 底盘指令坐标系下 x 轴目标速度，单位：m/s。
     * @param vy 底盘指令坐标系下 y 轴目标速度，单位：m/s。
     * @param wz z 轴目标角速度，单位：rad/s。
     */
    void SetTargetVelocity(float vx, float vy, float wz);

    /**
     * @brief 设置目标平移速度，保持当前目标旋转速度不变。
     * @param vx x 轴目标速度，单位：m/s。
     * @param vy y 轴目标速度，单位：m/s。
     */
    void SetTargetVelocity(float vx, float vy);

    /**
     * @brief 设置目标旋转速度。
     * @param wz z 轴目标角速度，单位：rad/s。
     */
    void SetTargetRotateVelocity(float wz);

    /**
     * @brief 更新当前航向角误差，用于跟随/陀螺模式坐标变换。
     * @param yaw_error_deg 相对航向误差（角度），会归一化到 [-180, 180]。
     */
    void SetYawErrorDeg(float yaw_error_deg);

    /**
     * @brief 清空指令并强制进入停止模式。
     */
    void Stop();

    /**
     * @brief 获取当前控制模式。
     * @return 当前底盘模式。
     */
    Chassis_Mode_e GetMode() const
    {
        return mode_;
    }

    /**
     * @brief 获取估计实际 x 向速度。
     * @return 估计 vx，单位：m/s。
     */
    float GetActualVx() const
    {
        return actual_vx_;
    }

    /**
     * @brief 获取估计实际 y 向速度。
     * @return 估计 vy，单位：m/s。
     */
    float GetActualVy() const
    {
        return actual_vy_;
    }

    /**
     * @brief 获取估计实际 z 轴角速度。
     * @return 估计 wz，单位：rad/s。
     */
    float GetActualWz() const
    {
        return actual_wz_;
    }

    ChassisDebugSnapshot_t GetDebugSnapshot() const;

private:
    /**
     * @brief 单个轮电机反馈帧的 CAN 接收回调。
     * @param device Motor_DJI 对象指针。
     * @param frame 接收到的 CAN 帧。
     */
    static void MotorRxCallback(void* device, const CAN_Frame_t* frame);

    /**
     * @brief 单个轮电机离线回调。
     * @param device Motor_DJI 对象指针。
     */
    static void MotorOfflineCallback(void* device);

    /**
     * @brief 向 CAN 设备管理器注册四个轮电机。
     */
    void RegisterMotorCanDevices();

    /**
     * @brief 跟随模式求解：航向 PID + 指令坐标变换。
     */
    void ComputeFollowMode();

    /**
     * @brief 陀螺模式求解：指令坐标变换 + 旋转速度选择。
     */
    void ComputeSpinMode();

    /**
     * @brief 按配置最大值限制平移速度指令。
     */
    void LimitTranslationSpeed();

    /**
     * @brief 根据电机剩余转速裕量限制旋转速度。
     */
    void LimitRotationSpeed();

    /**
     * @brief 将底盘指令解算为各轮目标转速，并估计实际底盘速度。
     */
    void DecodeWheelSpeed();

    /**
     * @brief 执行电机内部控制器。
     */
    void UpdateMotors();

    /**
     * @brief 按 ID 分组打包并发送 DJI 电机控制帧。
     */
    void SendMotorCommand();

    /**
     * @brief 清空指令与速度估计，并将电机输出置零。
     */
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

    Class_PID yaw_follow_pid_;

    Chassis_Mode_e mode_;

    float target_vx_;
    float target_vy_;
    float target_wz_;

    float command_vx_;
    float command_vy_;
    float command_wz_;

    float actual_vx_;
    float actual_vy_;
    float actual_wz_;

    float yaw_error_deg_;
    float filtered_yaw_error_deg_;
};

#endif

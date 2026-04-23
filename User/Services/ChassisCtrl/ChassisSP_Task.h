#ifndef CHASSISSP_TASK_H
#define CHASSISSP_TASK_H

#include <stdint.h>

#include "CANTask.h"
#include "MotorTask_DJI.h"
#include "PIDTask.h"

/**
 * @file ChassisSP_Task.h
 * @brief Four-wheel chassis speed controller for omni/mecanum kinematics.
 */

/**
 * @brief Chassis control mode.
 */
typedef enum
{
    CHASSIS_MODE_STOP = 0, /**< Output zero command and hold motors in stop state. */
    CHASSIS_MODE_FOLLOW,   /**< Follow yaw reference by PID, translation command remains available. */
    CHASSIS_MODE_SPIN,     /**< Keep spinning at target/default angular speed while allowing translation. */
    CHASSIS_MODE_DEBUG,    /**< Directly use target (vx, vy, wz) without follow/spin logic. */
} Chassis_Mode_e;

/**
 * @brief Speed-level chassis controller for 4 DJI wheel motors.
 *
 * @details
 *  - Maintains four wheel motor speed loops.
 *  - Supports follow mode, spin mode, debug direct-drive mode, and stop mode.
 *  - Applies translation/rotation limiting before wheel speed decoding.
 *  - Decodes wheel feedback to estimated chassis velocity (vx, vy, wz).
 */
class Chassis_SP
{
public:
    /** @brief Global singleton instance. */
    static Chassis_SP chassis_sp;

    /**
     * @brief Construct controller object and reset all internal states.
     */
    Chassis_SP();

    /**
     * @brief Initialize motor PID loops, follow PID, CAN registration and stop state.
     */
    void Init();

    /**
     * @brief Run one control cycle.
     * @details
     * Call periodically in RTOS task (recommended 1 kHz).
     */
    void Service();

    /**
     * @brief Set chassis work mode.
     * @param mode Target control mode.
     */
    void SetMode(Chassis_Mode_e mode);

    /**
     * @brief Set target translation and rotation velocity.
     * @param vx Target x-axis velocity in chassis command frame, unit: m/s.
     * @param vy Target y-axis velocity in chassis command frame, unit: m/s.
     * @param wz Target z-axis angular velocity, unit: rad/s.
     */
    void SetTargetVelocity(float vx, float vy, float wz);

    /**
     * @brief Set target translation velocity and keep current target rotation.
     * @param vx Target x-axis velocity, unit: m/s.
     * @param vy Target y-axis velocity, unit: m/s.
     */
    void SetTargetVelocity(float vx, float vy);

    /**
     * @brief Set target rotation velocity.
     * @param wz Target z-axis angular velocity, unit: rad/s.
     */
    void SetTargetRotateVelocity(float wz);

    /**
     * @brief Update current yaw error used by follow/spin coordinate transform.
     * @param yaw_error_deg Relative yaw error in degree, normalized into [-180, 180].
     */
    void SetYawErrorDeg(float yaw_error_deg);

    /**
     * @brief Reset command and force stop mode.
     */
    void Stop();

    /**
     * @brief Get current control mode.
     * @return Current chassis mode.
     */
    Chassis_Mode_e GetMode() const
    {
        return mode_;
    }

    /**
     * @brief Get estimated actual x velocity.
     * @return Estimated vx, unit: m/s.
     */
    float GetActualVx() const
    {
        return actual_vx_;
    }

    /**
     * @brief Get estimated actual y velocity.
     * @return Estimated vy, unit: m/s.
     */
    float GetActualVy() const
    {
        return actual_vy_;
    }

    /**
     * @brief Get estimated actual angular velocity around z.
     * @return Estimated wz, unit: rad/s.
     */
    float GetActualWz() const
    {
        return actual_wz_;
    }

private:
    /**
     * @brief CAN receive callback for one wheel motor feedback frame.
     * @param device Motor_DJI object pointer.
     * @param frame Received CAN frame.
     */
    static void MotorRxCallback(void* device, const CAN_Frame_t* frame);

    /**
     * @brief Offline callback for one wheel motor.
     * @param device Motor_DJI object pointer.
     */
    static void MotorOfflineCallback(void* device);

    /**
     * @brief Register four wheel motors to CAN device manager.
     */
    void RegisterMotorCanDevices();

    /**
     * @brief Follow mode solver: yaw PID + command frame transform.
     */
    void ComputeFollowMode();

    /**
     * @brief Spin mode solver: command frame transform + spin speed selection.
     */
    void ComputeSpinMode();

    /**
     * @brief Limit command translation speed by configured maximum.
     */
    void LimitTranslationSpeed();

    /**
     * @brief Limit rotation speed by remaining motor rpm margin.
     */
    void LimitRotationSpeed();

    /**
     * @brief Decode chassis command to per-wheel target speed and estimate actual speed.
     */
    void DecodeWheelSpeed();

    /**
     * @brief Run motor internal controllers.
     */
    void UpdateMotors();

    /**
     * @brief Pack and send DJI motor command frames by ID group.
     */
    void SendMotorCommand();

    /**
     * @brief Clear command, clear speed estimation and set zero output to motors.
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

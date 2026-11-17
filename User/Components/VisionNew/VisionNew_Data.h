#ifndef VISION_NEW_DATA_H
#define VISION_NEW_DATA_H

#include "stm32h7xx_hal.h"
#include "Messaging.h"

/**
 * @brief 自瞄->电控
 */
struct __packed Autoaim_Command
{
    float target_yaw;                 // deg
    float target_pitch;               // deg
    float target_yaw_velocity;        // deg/s
    float target_pitch_velocity;      // deg/s
    float target_yaw_acceleration;    // deg/s^2
    float target_pitch_acceleration;  // deg/s^2
    uint8_t state;                    // 0错误 1丢失目标 2追踪中 3发弹 4扫描中 (省流: 3发弹 其余不发弹)
};

/**
 * @brief 电控->自瞄
 */
struct __packed Autoaim_Feedback
{
    uint8_t mode;           // 0不开自瞄 1开自瞄
    float yaw;              // deg
    float pitch;            // deg
    float yaw_velocity;     // deg/s
    float pitch_velocity;   // deg/s
    float roll;             // deg
    float delta_yaw_angle;  // deg
    float bullet_speed;     // m/s
};

/**
 * @brief 电控->决策 (非哨兵车只需填写color字段)
 */
struct __packed Decision_Feedback
{
    int8_t color;  // 己方颜色 1蓝 2红
    uint16_t hp;
};

#endif  // VISION_NEW_DATA_H

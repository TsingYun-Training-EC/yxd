#ifndef VISION_DATA_H
#define VISION_DATA_H

#include <cstdint>

/**
 * @brief 视觉接收数据帧
 */
struct __packed VisionRecvData
{
    float target_yaw;               // offset 0-3,   deg
    float target_yaw_velocity;      // offset 4-7,   deg/s
    float target_yaw_acceleration;  // offset 8-11,  deg/s^2
    float target_pitch;             // offset 12-15, deg
    float target_pitch_velocity;    // offset 16-19, deg/s
    float target_pitch_acceleration; // offset 20-23, deg/s^2
    uint8_t state;                  // offset 24,    见 AimState 枚举
};

/**
 * @brief 视觉发送数据帧
 */
struct __packed VisionSendData
{
    uint8_t mode;          // offset 0,    VisionMode 枚举
    float yaw;             // offset 1-4,  deg
    float pitch;           // offset 5-8,  deg
    float yaw_velocity;    // offset 9-12, deg/s
    float pitch_velocity;  // offset 13-16,deg/s
    float bullet_speed;    // offset 17-20,m/s
    int8_t color;          // offset 21,  见 TeamColor 枚举
};

#endif  // VISION_DATA_H

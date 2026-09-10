#ifndef ATTITUDE_DATA_CORE_H
#define ATTITUDE_DATA_CORE_H

/**
 * @brief 欧拉角
 */
struct EulerAngle
{
    float pitch = 0.0f;  // pitch角度 (deg, -90 ~ +90)
    float yaw = 0.0f;    // yaw角度 (deg, -180 ~ 180)
    float roll = 0.0f;   // roll角度 (deg, -180 ~ +180)
};

/**
 * @brief 三轴角速度
 */
struct AngularSpeed
{
    float x = 0.0f;  // 角速度X (deg/s)
    float y = 0.0f;  // 角速度Y (deg/s)
    float z = 0.0f;  // 角速度Z (deg/s)
};

#endif  // ATTITUDE_DATA_CORE_H

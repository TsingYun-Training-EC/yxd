#ifndef IMU_DATA_H
#define IMU_DATA_H

#include "Attitude_Data.h"

/**
 * @brief IMU输出数据格式
 * @details 具体坐标系定义，请参考 Docs/Conventions.md
 */
struct IMU_Data_t
{
    float yaw;     // yaw角度 (deg, -180 ~ 180)
    float pitch;   // pitch角度 (deg, -90 ~ +90)
    float roll;    // roll角度 (deg, -180 ~ +180)
    float gyr_X;   // 角速度X (deg/s)
    float gyr_Y;   // 角速度Y (deg/s)
    float gyr_Z;   // 角速度Z (deg/s)
    float acc_X;   // 加速度X (G)
    float acc_Y;   // 加速度Y (G)
    float acc_Z;   // 加速度Z (G)
    float quat_W;  // 四元数W
    float quat_X;  // 四元数X
    float quat_Y;  // 四元数Y
    float quat_Z;  // 四元数Z

    /**
     * @brief 转化为标准姿态数据格式
     * @param imu_data IMU数据
     * @return 姿态数据
     */
    static AttitudeData ToAttitude(const IMU_Data_t& imu_data);
};

using IMU_TransformFunc = IMU_Data_t(const IMU_Data_t& src);  // IMU坐标系变换函数

#endif  // IMU_DATA_H

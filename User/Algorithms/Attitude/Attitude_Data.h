#ifndef ATTITUDE_DATA_H
#define ATTITUDE_DATA_H

#include "Attitude_Data_Core.h"
#include "quaternion.h"

/**
 * @brief 姿态数据
 * @brief 三轴 角度&角速度
 */
struct AttitudeData
{
    EulerAngle angle{};    // 欧拉角
    AngularSpeed speed{};  // 三轴角速度

    float yaw_speed() const;    // yaw轴速度(导数) (deg/s)
    float pitch_speed() const;  // pitch轴速度(导数) (deg/s)
    float roll_speed() const;   // roll轴速度(导数) (deg/s)

    /**
     * @brief 获取对应的姿态四元数
     */
    Quaternion quaternion() const;

    /**
     * @brief 转换到目标坐标系
     * @param source_from_target 将目标坐标系向量旋转至当前坐标系的非零四元数
     * @return 目标坐标系下的姿态数据
     */
    AttitudeData transformed(const Quaternion& source_from_target) const;

    /**
     * @brief 转换到目标坐标系 (仿函数)
     */
    struct Transform
    {
        Quaternion source_from_target;

        /**
         * @brief 转换到目标坐标系 (仿函数)
         * @param source_from_target 将目标坐标系向量旋转至当前坐标系的非零四元数
         * @return 目标坐标系下的姿态数据
         */
        Transform(const Quaternion& source_from_target) : source_from_target(source_from_target)
        {
        }

        /**
         * @brief 转换到目标坐标系 (仿函数)
         * @param source_from_target 将目标坐标系向量旋转至当前坐标系的欧拉角
         * @return 目标坐标系下的姿态数据
         */
        Transform(const EulerAngle& source_from_target);

        AttitudeData operator()(const AttitudeData& raw)
        {
            return raw.transformed(source_from_target);
        }
    };
};

#endif  // ATTITUDE_DATA_H

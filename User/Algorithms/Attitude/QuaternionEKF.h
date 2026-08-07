#ifndef QUATERNION_EKF_H
#define QUATERNION_EKF_H

#include "matrix.h"

/**
 * @brief 四元数姿态解算结果
 */
struct QuaternionEKFResult
{
    float quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};  // W、X、Y、Z
    float euler_angle_rad[3]{};                       // Yaw、Pitch、Roll
    float rotation_matrix[3][3]{};                    // 机体系到里程计系
    float accel_chi_square_loss = 0.0f;               // 加速度观测卡方值
};

/**
 * @brief 基于陀螺仪预测和加速度观测的四元数EKF
 * @details 算法模型和参数移植自dm02_test中的BMI088解算，仅针对4状态、3输入、3观测场景。
 * @note 原算法来自USTC-RoboWalker 2025赛季BMI088实现。
 */
class QuaternionEKF
{
public:
    /**
     * @brief 使用静止重力方向初始化姿态
     * @param accel_mps2 加速度计数据，单位m/s^2
     * @return 初始化是否成功
     */
    bool Init(const float accel_mps2[3]);

    /**
     * @brief 执行一次预测和观测更新
     * @param gyro_radps 陀螺仪数据，单位rad/s
     * @param accel_mps2 加速度计数据，单位m/s^2
     * @param delta_time_s 采样间隔，单位s
     * @return 解算是否成功
     */
    bool Update(const float gyro_radps[3], const float accel_mps2[3], float delta_time_s);

    /**
     * @brief 获取最近一次解算结果
     */
    const QuaternionEKFResult& GetResult() const;

    /**
     * @brief 重置滤波器
     */
    void Reset();

    /**
     * @brief 判断滤波器是否完成初始化
     */
    bool Initialized() const;

private:
    Matrixf<4, 1> quaternion_{};
    Matrixf<4, 4> covariance_{};
    QuaternionEKFResult result_{};
    bool initialized_ = false;

    bool Predict(const float gyro_radps[3], float delta_time_s);
    void UpdateResult();
};

#endif  // QUATERNION_EKF_H

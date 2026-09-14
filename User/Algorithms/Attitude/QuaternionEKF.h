#ifndef QUATERNION_EKF_H
#define QUATERNION_EKF_H

#include <cstdint>

#include "matrix.h"

/**
 * @brief 四元数姿态解算结果
 */
struct QuaternionEKFResult
{
    float quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f};  // W、X、Y、Z
    float euler_angle_rad[3]{};                      // Yaw、Pitch、Roll (ZYX航空序，与框架Z-X-Y约定不同；框架侧输出请由四元数重新提取)
    float yaw_total_angle_rad = 0.0f;                // 连续Yaw角
    float rotation_matrix[3][3]{};                   // 机体系到里程计系
    float accel_chi_square_loss = 0.0f;              // 加速度观测卡方值
    float gyro_bias_radps[3]{};                      // 陀螺仪零偏估计值
    float corrected_gyro_radps[3]{};                 // 扣除零偏后的角速度
    float orientation_cosine_rad[3]{};               // 重力方向余弦角
    bool converged = false;                          // 卡方检验收敛状态
    bool stable = false;                             // 静止状态判定
};

/**
 * @brief 基于陀螺仪预测和加速度观测的四元数EKF
 * @details 移植自SHARK Infantry Balance的六状态BMI088解算：四元数及X/Y轴陀螺零偏。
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
    Matrixf<6, 1> state_{};
    Matrixf<6, 6> covariance_{};
    QuaternionEKFResult result_{};
    bool initialized_ = false;
    bool converged_ = false;
    bool stable_ = false;
    uint32_t error_count_ = 0;
    uint32_t update_count_ = 0;
    float yaw_angle_last_rad_ = 0.0f;
    int32_t yaw_round_count_ = 0;
    float accel_filtered_mps2_[3]{};

    bool Predict(const float gyro_radps[3], float delta_time_s);
    void UpdateResult();
};

#endif  // QUATERNION_EKF_H

#ifndef BMI088_DATA_H
#define BMI088_DATA_H

#include <cstdint>

/**
 * @brief BMI088调试与绘图数据
 */
struct BMI088DiagnosticData
{
    float original_accel_mps2[3]{};
    float original_gyro_radps[3]{};
    float accel_odom_mps2[3]{};
    float gyro_odom_radps[3]{};
    float motion_accel_body_mps2[3]{};
    float gyro_derivative_radps2[3]{};
    float gyro_bias_radps[3]{};
    float temperature_celsius = 0.0f;
    float accel_chi_square_loss = 0.0f;
    float yaw_total_angle_deg = 0.0f;
    float accel_orientation_cosine_rad[3]{};
    float calculating_time_us = 0.0f;
    float fusion_delta_time_s = 0.0f;
    float gyro_offset_radps[3]{};
    float accel_scale = 1.0f;
    uint32_t calibration_sample_count = 0;
    uint32_t calibration_restart_count = 0;
    bool calibrated = false;
};

#endif  // BMI088_DATA_H

#ifndef BMI088_DATA_H
#define BMI088_DATA_H

/**
 * @brief BMI088调试与绘图数据
 */
struct BMI088DiagnosticData
{
    float original_accel_mps2[3]{};
    float original_gyro_radps[3]{};
    float accel_odom_mps2[3]{};
    float gyro_odom_radps[3]{};
    float temperature_celsius = 0.0f;
    float accel_chi_square_loss = 0.0f;
    float calculating_time_us = 0.0f;
};

#endif  // BMI088_DATA_H

#ifndef BMI088_H
#define BMI088_H

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "BMI088_Data.h"
#include "IMU_Data.h"
#include "Messaging.h"
#include "QuaternionEKF.h"
#include "Task_Para.h"
#include "stm32h7xx_hal.h"

/**
 * @brief BMI088 SPI驱动与姿态解算任务
 * @details 初始化阶段直接写入配置，运行阶段通过SPI中断读取传感器。
 */
class BMI088
{
public:
    SPI_HandleTypeDef* spi_handle = nullptr;
    GPIO_TypeDef* accel_cs_port = nullptr;
    uint16_t accel_cs_pin = 0;
    GPIO_TypeDef* gyro_cs_port = nullptr;
    uint16_t gyro_cs_pin = 0;
    IMU_TransformFunc* transform_func = nullptr;

    Output<IMU_Data_t> imu_data_out{};
    IMU_Data_t data{};
    BMI088DiagnosticData diagnostic_data{};

    /**
     * @brief 初始化BMI088
     */
    void Init();

    /**
     * @brief 读取传感器、执行姿态解算并发布数据
     * @param now_ms 当前RTOS时间，单位ms
     */
    void Service(uint32_t now_ms);

    /**
     * @brief 检查BMI088数据是否在线
     */
    bool HealthCheck();

    /**
     * @brief 判断BMI088是否在线
     */
    bool Online() const;

    /**
     * @brief 获取任务参数
     */
    static TaskPara GetTaskPara();

    /**
     * @brief 保留统一ISR路由所需的HAL SPI回调入口
     */
    static void SpiTxCpltCallback(SPI_HandleTypeDef* spi);
    static void SpiTxRxCpltCallback(SPI_HandleTypeDef* spi);
    static void SpiErrorCallback(SPI_HandleTypeDef* spi);

private:
    enum class State : uint8_t
    {
        kUninitialized,
        kReady
    };

    enum class Sensor : uint8_t
    {
        kAccel,
        kGyro
    };

    enum class TransferState : uint8_t
    {
        kIdle,
        kReadingGyro,
        kGyroComplete,
        kReadingAccel,
        kAccelComplete,
        kReadingTemperature,
        kTemperatureComplete,
        kError
    };

    static BMI088* instance_;

    QuaternionEKF attitude_filter_{};
    State state_ = State::kUninitialized;
    std::atomic<TransferState> transfer_state_{TransferState::kIdle};

    uint8_t tx_buffer_[16]{};
    uint8_t rx_buffer_[16]{};
    size_t payload_offset_ = 0;
    size_t payload_length_ = 0;

    uint32_t next_temperature_time_ = 0;
    std::atomic<uint32_t> last_received_time_{0};
    uint32_t last_fusion_cycle_ = 0;
    float fusion_delta_time_s_ = 0.0f;
    std::atomic<uint32_t> communication_error_count_{0};

    float accel_mps2_[3]{};
    float gyro_radps_[3]{};
    float raw_accel_mps2_[3]{};
    float raw_gyro_radps_[3]{};
    float gyro_offset_radps_[3]{};
    float calibration_gyro_sum_[3]{};
    float calibration_gyro_min_[3]{};
    float calibration_gyro_max_[3]{};
    float calibration_accel_norm_sum_ = 0.0f;
    float calibration_accel_norm_min_ = 0.0f;
    float calibration_accel_norm_max_ = 0.0f;
    float accel_scale_ = 1.0f;
    uint32_t calibration_sample_count_ = 0;
    uint32_t calibration_restart_count_ = 0;
    uint32_t calibration_log_cooldown_ = 0;
    bool calibrated_ = false;
    float initial_accel_sum_mps2_[3]{};
    uint32_t initial_accel_sample_count_ = 0;
    float last_gyro_radps_[3]{};
    float gyro_derivative_radps2_[3]{};
    float motion_accel_body_mps2_[3]{};

    bool ReadRegisters(Sensor sensor, uint8_t register_address, size_t length);
    bool StartReadRegisters(Sensor sensor, uint8_t register_address, size_t length, TransferState transfer_state);
    bool WriteRegister(Sensor sensor, uint8_t register_address, uint8_t value);
    bool UpdateCalibration();
    bool RestartCalibration(const char* reason);
    void ResetCalibrationWindow();
    bool CalculateAttitude(uint32_t sample_cycle);
    void PublishData(uint32_t now_ms);
    bool ParseAccel();
    bool ParseGyro();
    void ParseTemperature();
    uint8_t ReadPayloadByte(size_t index) const;
};

#endif  // BMI088_H

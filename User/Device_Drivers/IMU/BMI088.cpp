#include "BMI088.h"

#include <cassert>
#include <cstring>

#include "Plot.h"
#include "elog.h"
#include "quaternion.h"

namespace
{
    constexpr float K_PI = 3.14159265358979323846f;
    constexpr float DEG_TO_RAD = K_PI / 180.0f;
    constexpr float RAD_TO_DEG = 180.0f / K_PI;
    constexpr float GRAVITY_ACCELERATION = 9.7947f;

    constexpr uint8_t ACCEL_CHIP_ID_REGISTER = 0x00;
    constexpr uint8_t ACCEL_CHIP_ID = 0x1E;
    constexpr uint8_t ACCEL_DATA_REGISTER = 0x12;
    constexpr uint8_t ACCEL_TEMPERATURE_REGISTER = 0x22;
    constexpr uint8_t ACCEL_SOFT_RESET_REGISTER = 0x7E;

    constexpr uint8_t GYRO_CHIP_ID_REGISTER = 0x00;
    constexpr uint8_t GYRO_CHIP_ID = 0x0F;
    constexpr uint8_t GYRO_DATA_REGISTER = 0x02;
    constexpr uint8_t GYRO_SOFT_RESET_REGISTER = 0x14;
    constexpr uint8_t SPI_READ_MASK = 0x80;

    constexpr uint32_t SPI_TRANSFER_TIMEOUT_MS = 50;
    constexpr uint32_t OFFLINE_THRESHOLD_MS = 100;
    constexpr uint32_t TEMPERATURE_PERIOD_MS = 128;
    constexpr uint32_t CALIBRATION_SETTLING_SAMPLE_COUNT = 1000;   // 静置等待期样本数，期间样本全部丢弃
    constexpr uint32_t CALIBRATION_AVERAGING_SAMPLE_COUNT = 2000;  // 有效平均窗口样本数，用于估计零偏与重力模长
    constexpr float CALIBRATION_ACCEL_RANGE_MPS2 = 0.5f;
    constexpr float CALIBRATION_GYRO_RANGE_RADPS = 0.15f;
    constexpr uint32_t CALIBRATION_WARN_INTERVAL_SAMPLES = 1600;

    struct RegisterConfig
    {
        uint8_t address;
        uint8_t value;
        uint32_t settling_time_ms;
    };

    int16_t DecodeInt16(const uint8_t* bytes)
    {
        return static_cast<int16_t>(static_cast<uint16_t>(bytes[0]) | (static_cast<uint16_t>(bytes[1]) << 8));
    }

    void BusyWaitMilliseconds(uint32_t delay_ms)
    {
        const uint32_t cycles_per_millisecond = SystemCoreClock / 1000U;
        const uint32_t wait_cycles = cycles_per_millisecond * delay_ms;
        const uint32_t start_cycle = DWT->CYCCNT;
        while (static_cast<uint32_t>(DWT->CYCCNT - start_cycle) < wait_cycles)
        {
        }
    }
}  // namespace

BMI088* BMI088::instance_ = nullptr;

void BMI088::Init()
{
    instance_ = this;
    state_ = State::kUninitialized;
    transfer_state_.store(TransferState::kIdle, std::memory_order_relaxed);
    communication_error_count_.store(0, std::memory_order_relaxed);
    last_received_time_.store(0, std::memory_order_release);
    next_temperature_time_ = 0;
    last_fusion_cycle_ = 0;
    fusion_delta_time_s_ = 0.0f;
    payload_offset_ = 0;
    payload_length_ = 0;
    std::memset(tx_buffer_, 0, sizeof(tx_buffer_));
    std::memset(rx_buffer_, 0, sizeof(rx_buffer_));
    std::memset(accel_mps2_, 0, sizeof(accel_mps2_));
    std::memset(gyro_radps_, 0, sizeof(gyro_radps_));
    std::memset(raw_accel_mps2_, 0, sizeof(raw_accel_mps2_));
    std::memset(raw_gyro_radps_, 0, sizeof(raw_gyro_radps_));
    std::memset(gyro_offset_radps_, 0, sizeof(gyro_offset_radps_));
    calibration_restart_count_ = 0;
    calibration_log_cooldown_ = 0;
    calibrated_ = false;
    accel_scale_ = 1.0f;
    ResetCalibrationWindow();
    std::memset(initial_accel_sum_mps2_, 0, sizeof(initial_accel_sum_mps2_));
    initial_accel_sample_count_ = 0;
    std::memset(last_gyro_radps_, 0, sizeof(last_gyro_radps_));
    std::memset(gyro_derivative_radps2_, 0, sizeof(gyro_derivative_radps2_));
    std::memset(motion_accel_body_mps2_, 0, sizeof(motion_accel_body_mps2_));
    data = {};
    diagnostic_data = {};
    attitude_filter_.Reset();
    imu_data_out.setExpiry(10);

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    if (accel_cs_port != nullptr)
        HAL_GPIO_WritePin(accel_cs_port, accel_cs_pin, GPIO_PIN_SET);
    if (gyro_cs_port != nullptr)
        HAL_GPIO_WritePin(gyro_cs_port, gyro_cs_pin, GPIO_PIN_SET);

    constexpr RegisterConfig ACCEL_CONFIG[] = {
        {0x7D, 0x04, 5},  // 开启加速度计电源
        {0x7C, 0x00, 5},  // 进入正常工作模式
        {0x40, 0xAA, 2},  // 800Hz，Normal带宽
        {0x41, 0x01, 2},  // +/-6g量程
    };
    constexpr RegisterConfig GYRO_CONFIG[] = {
        {0x0F, 0x00, 2},  // +/-2000deg/s量程
        {0x10, 0x81, 2},  // 2000Hz，230Hz带宽
    };

    auto report_initialization_failure = [this](const char* step)
    {
        communication_error_count_.fetch_add(1, std::memory_order_relaxed);
        elog_error("BMI088", "Initialization failed at %s", step);
    };
    auto read_register = [this](Sensor sensor, uint8_t address, uint8_t& value)
    {
        if (!ReadRegisters(sensor, address, 1))
            return false;
        value = ReadPayloadByte(0);
        return true;
    };

    uint8_t register_value = 0;

    // 加速度计上电后首次SPI读取仅用于切换接口，返回数据无效。
    (void)read_register(Sensor::kAccel, ACCEL_CHIP_ID_REGISTER, register_value);
    BusyWaitMilliseconds(1);
    if (!read_register(Sensor::kAccel, ACCEL_CHIP_ID_REGISTER, register_value) ||
        register_value != ACCEL_CHIP_ID)
    {
        report_initialization_failure("accelerometer probe");
        return;
    }

    if (!WriteRegister(Sensor::kAccel, ACCEL_SOFT_RESET_REGISTER, 0xB6))
    {
        report_initialization_failure("accelerometer reset");
        return;
    }
    BusyWaitMilliseconds(50);

    // 软复位后接口状态也会复位，因此重新执行dummy read并校验芯片ID。
    (void)read_register(Sensor::kAccel, ACCEL_CHIP_ID_REGISTER, register_value);
    BusyWaitMilliseconds(1);
    if (!read_register(Sensor::kAccel, ACCEL_CHIP_ID_REGISTER, register_value) ||
        register_value != ACCEL_CHIP_ID)
    {
        report_initialization_failure("accelerometer verification");
        return;
    }

    for (const auto& config : ACCEL_CONFIG)
    {
        if (!WriteRegister(Sensor::kAccel, config.address, config.value))
        {
            report_initialization_failure("accelerometer configuration write");
            return;
        }
        BusyWaitMilliseconds(config.settling_time_ms);
        if (!read_register(Sensor::kAccel, config.address, register_value) ||
            register_value != config.value)
        {
            report_initialization_failure("accelerometer configuration verification");
            return;
        }
    }

    if (!read_register(Sensor::kGyro, GYRO_CHIP_ID_REGISTER, register_value) ||
        register_value != GYRO_CHIP_ID)
    {
        report_initialization_failure("gyroscope probe");
        return;
    }
    if (!WriteRegister(Sensor::kGyro, GYRO_SOFT_RESET_REGISTER, 0xB6))
    {
        report_initialization_failure("gyroscope reset");
        return;
    }
    BusyWaitMilliseconds(50);
    if (!read_register(Sensor::kGyro, GYRO_CHIP_ID_REGISTER, register_value) ||
        register_value != GYRO_CHIP_ID)
    {
        report_initialization_failure("gyroscope verification");
        return;
    }

    for (const auto& config : GYRO_CONFIG)
    {
        if (!WriteRegister(Sensor::kGyro, config.address, config.value))
        {
            report_initialization_failure("gyroscope configuration write");
            return;
        }
        BusyWaitMilliseconds(config.settling_time_ms);
        if (!read_register(Sensor::kGyro, config.address, register_value) ||
            register_value != config.value)
        {
            report_initialization_failure("gyroscope configuration verification");
            return;
        }
    }

    state_ = State::kReady;
    elog_info("BMI088", "Initialized");
}

void BMI088::Service(uint32_t now_ms)
{
    if (state_ != State::kReady)
        return;

    switch (transfer_state_.load(std::memory_order_acquire))
    {
        case TransferState::kIdle:
            if (!StartReadRegisters(Sensor::kGyro, GYRO_DATA_REGISTER, 6, TransferState::kReadingGyro))
                communication_error_count_.fetch_add(1, std::memory_order_relaxed);
            break;

        case TransferState::kReadingGyro:
        case TransferState::kReadingAccel:
        case TransferState::kReadingTemperature:
            break;

        case TransferState::kGyroComplete:
            transfer_state_.store(TransferState::kIdle, std::memory_order_relaxed);
            if (!ParseGyro() ||
                !StartReadRegisters(Sensor::kAccel, ACCEL_DATA_REGISTER, 6, TransferState::kReadingAccel))
                communication_error_count_.fetch_add(1, std::memory_order_relaxed);
            break;

        case TransferState::kAccelComplete:
            {
                transfer_state_.store(TransferState::kIdle, std::memory_order_relaxed);
                if (!ParseAccel())
                {
                    communication_error_count_.fetch_add(1, std::memory_order_relaxed);
                    break;
                }

                last_received_time_.store(now_ms, std::memory_order_release);
                const uint32_t sample_cycle = DWT->CYCCNT;
                const bool calibrated = UpdateCalibration();
                diagnostic_data.calibration_sample_count = calibration_sample_count_;
                diagnostic_data.calibration_restart_count = calibration_restart_count_;
                diagnostic_data.calibrated = calibrated_;
                diagnostic_data.accel_scale = accel_scale_;
                for (size_t axis = 0; axis < 3; ++axis)
                {
                    diagnostic_data.original_accel_mps2[axis] = raw_accel_mps2_[axis];
                    diagnostic_data.original_gyro_radps[axis] = raw_gyro_radps_[axis];
                    diagnostic_data.gyro_offset_radps[axis] = gyro_offset_radps_[axis];
                }
                if (calibrated && CalculateAttitude(sample_cycle))
                    PublishData(now_ms);

                if (static_cast<int32_t>(now_ms - next_temperature_time_) >= 0)
                {
                    if (!StartReadRegisters(Sensor::kAccel, ACCEL_TEMPERATURE_REGISTER, 2, TransferState::kReadingTemperature))
                        communication_error_count_.fetch_add(1, std::memory_order_relaxed);
                    next_temperature_time_ = now_ms + TEMPERATURE_PERIOD_MS;
                }
                else if (!StartReadRegisters(Sensor::kGyro, GYRO_DATA_REGISTER, 6, TransferState::kReadingGyro))
                {
                    communication_error_count_.fetch_add(1, std::memory_order_relaxed);
                }
                break;
            }

        case TransferState::kTemperatureComplete:
            ParseTemperature();
            transfer_state_.store(TransferState::kIdle, std::memory_order_relaxed);
            if (!StartReadRegisters(Sensor::kGyro, GYRO_DATA_REGISTER, 6, TransferState::kReadingGyro))
                communication_error_count_.fetch_add(1, std::memory_order_relaxed);
            break;

        case TransferState::kError:
            communication_error_count_.fetch_add(1, std::memory_order_relaxed);
            transfer_state_.store(TransferState::kIdle, std::memory_order_release);
            break;
    }
}

bool BMI088::HealthCheck()
{
    if (state_ != State::kReady)
    {
        elog_warn("BMI088", "Driver is not initialized");
        return false;
    }

    if (!Online())
    {
        uint32_t last_received_time = last_received_time_.load(std::memory_order_acquire);
        uint32_t error_count = communication_error_count_.load(std::memory_order_relaxed);
        elog_warn("BMI088", "Data offline, last update: %lums ago, SPI errors: %lu", static_cast<unsigned long>(HAL_GetTick() - last_received_time), static_cast<unsigned long>(error_count));
        return false;
    }
    return true;
}

bool BMI088::Online() const
{
    uint32_t last_received_time = last_received_time_.load(std::memory_order_acquire);
    return last_received_time != 0 && HAL_GetTick() - last_received_time <= OFFLINE_THRESHOLD_MS;
}

TaskPara BMI088::GetTaskPara()
{
    return {
        .period_ms = 1,
        .stack_words = 1024,
        .priority = kPriorityHardRealtime,
        .timeout = 20,
    };
}

void BMI088::SpiTxCpltCallback(SPI_HandleTypeDef* spi)
{
    (void)spi;
}

void BMI088::SpiTxRxCpltCallback(SPI_HandleTypeDef* spi)
{
    BMI088* self = instance_;
    if (self == nullptr || spi != self->spi_handle)
        return;

    TransferState transfer_state =
        self->transfer_state_.load(std::memory_order_acquire);
    switch (transfer_state)
    {
        case TransferState::kReadingGyro:
            HAL_GPIO_WritePin(self->gyro_cs_port, self->gyro_cs_pin, GPIO_PIN_SET);
            self->transfer_state_.store(TransferState::kGyroComplete, std::memory_order_release);
            break;
        case TransferState::kReadingAccel:
        case TransferState::kReadingTemperature:
            HAL_GPIO_WritePin(self->accel_cs_port, self->accel_cs_pin, GPIO_PIN_SET);
            self->transfer_state_.store(
                transfer_state == TransferState::kReadingAccel ? TransferState::kAccelComplete : TransferState::kTemperatureComplete,
                std::memory_order_release
            );
            break;
        default:
            break;
    }
}

void BMI088::SpiErrorCallback(SPI_HandleTypeDef* spi)
{
    BMI088* self = instance_;
    if (self == nullptr || spi != self->spi_handle)
        return;

    switch (self->transfer_state_.load(std::memory_order_acquire))
    {
        case TransferState::kReadingGyro:
            HAL_GPIO_WritePin(self->gyro_cs_port, self->gyro_cs_pin, GPIO_PIN_SET);
            break;
        case TransferState::kReadingAccel:
        case TransferState::kReadingTemperature:
            HAL_GPIO_WritePin(self->accel_cs_port, self->accel_cs_pin, GPIO_PIN_SET);
            break;
        default:
            return;
    }
    self->transfer_state_.store(TransferState::kError, std::memory_order_release);
}

bool BMI088::ReadRegisters(Sensor sensor, uint8_t register_address, size_t length)
{
    if (spi_handle == nullptr || length == 0)
        return false;

    GPIO_TypeDef* cs_port = sensor == Sensor::kAccel ? accel_cs_port : gyro_cs_port;
    uint16_t cs_pin = sensor == Sensor::kAccel ? accel_cs_pin : gyro_cs_pin;
    if (cs_port == nullptr || length + (sensor == Sensor::kAccel ? 2U : 1U) > sizeof(tx_buffer_))
        return false;

    payload_offset_ = sensor == Sensor::kAccel ? 2 : 1;
    payload_length_ = length;
    size_t transfer_length = payload_offset_ + payload_length_;
    std::memset(tx_buffer_, 0, transfer_length);
    std::memset(rx_buffer_, 0, transfer_length);
    tx_buffer_[0] = register_address | SPI_READ_MASK;

    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(
        spi_handle, tx_buffer_, rx_buffer_, static_cast<uint16_t>(transfer_length), SPI_TRANSFER_TIMEOUT_MS
    );
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    return status == HAL_OK;
}

bool BMI088::StartReadRegisters(Sensor sensor, uint8_t register_address, size_t length, TransferState transfer_state)
{
    if (spi_handle == nullptr || length == 0 ||
        transfer_state_.load(std::memory_order_acquire) != TransferState::kIdle)
        return false;

    GPIO_TypeDef* cs_port = sensor == Sensor::kAccel ? accel_cs_port : gyro_cs_port;
    uint16_t cs_pin = sensor == Sensor::kAccel ? accel_cs_pin : gyro_cs_pin;
    if (cs_port == nullptr ||
        length + (sensor == Sensor::kAccel ? 2U : 1U) > sizeof(tx_buffer_))
        return false;

    payload_offset_ = sensor == Sensor::kAccel ? 2 : 1;
    payload_length_ = length;
    size_t transfer_length = payload_offset_ + payload_length_;
    std::memset(tx_buffer_, 0, transfer_length);
    std::memset(rx_buffer_, 0, transfer_length);
    tx_buffer_[0] = register_address | SPI_READ_MASK;

    transfer_state_.store(transfer_state, std::memory_order_release);
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_IT(
        spi_handle, tx_buffer_, rx_buffer_, static_cast<uint16_t>(transfer_length)
    );
    if (status != HAL_OK)
    {
        HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
        transfer_state_.store(TransferState::kIdle, std::memory_order_release);
        return false;
    }
    return true;
}

bool BMI088::WriteRegister(Sensor sensor, uint8_t register_address, uint8_t value)
{
    if (spi_handle == nullptr)
        return false;

    GPIO_TypeDef* cs_port = sensor == Sensor::kAccel ? accel_cs_port : gyro_cs_port;
    uint16_t cs_pin = sensor == Sensor::kAccel ? accel_cs_pin : gyro_cs_pin;
    if (cs_port == nullptr)
        return false;

    tx_buffer_[0] = register_address;
    tx_buffer_[1] = value;
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(spi_handle, tx_buffer_, 2, SPI_TRANSFER_TIMEOUT_MS);
    HAL_GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    return status == HAL_OK;
}

bool BMI088::UpdateCalibration()
{
    if (calibrated_)
    {
        for (size_t axis = 0; axis < 3; ++axis)
        {
            gyro_radps_[axis] = raw_gyro_radps_[axis] - gyro_offset_radps_[axis];
            accel_mps2_[axis] = raw_accel_mps2_[axis] * accel_scale_;
        }
        return true;
    }

    if (calibration_log_cooldown_ > 0)
        --calibration_log_cooldown_;

    const float accel_norm = sqrtf(raw_accel_mps2_[0] * raw_accel_mps2_[0] + raw_accel_mps2_[1] * raw_accel_mps2_[1] + raw_accel_mps2_[2] * raw_accel_mps2_[2]);
    bool sample_is_finite = std::isfinite(accel_norm);
    for (size_t axis = 0; axis < 3; ++axis)
        sample_is_finite = sample_is_finite && std::isfinite(raw_gyro_radps_[axis]);
    if (!sample_is_finite)
        return RestartCalibration("non-finite sample");

    if (calibration_sample_count_ == 0)
    {
        calibration_accel_norm_min_ = accel_norm;
        calibration_accel_norm_max_ = accel_norm;
        for (size_t axis = 0; axis < 3; ++axis)
            calibration_gyro_min_[axis] = calibration_gyro_max_[axis] = raw_gyro_radps_[axis];
        // 仅首次尝试记录开始，重试过程由warn覆盖，避免日志刷屏。
        if (calibration_restart_count_ == 0)
            elog_info("BMI088", "Calibration started, keep the robot still");
    }

    ++calibration_sample_count_;
    if (calibration_sample_count_ <= CALIBRATION_SETTLING_SAMPLE_COUNT)
        return false;
    const uint32_t averaging_sample_count =
        calibration_sample_count_ - CALIBRATION_SETTLING_SAMPLE_COUNT;
    if (averaging_sample_count == 1 && calibration_restart_count_ == 0)
        elog_info("BMI088", "Calibration 50%% complete");
    calibration_accel_norm_sum_ += accel_norm;
    calibration_accel_norm_min_ = fminf(calibration_accel_norm_min_, accel_norm);
    calibration_accel_norm_max_ = fmaxf(calibration_accel_norm_max_, accel_norm);
    for (size_t axis = 0; axis < 3; ++axis)
    {
        calibration_gyro_sum_[axis] += raw_gyro_radps_[axis];
        calibration_gyro_min_[axis] = fminf(calibration_gyro_min_[axis], raw_gyro_radps_[axis]);
        calibration_gyro_max_[axis] = fmaxf(calibration_gyro_max_[axis], raw_gyro_radps_[axis]);
    }

    bool moved = calibration_accel_norm_max_ - calibration_accel_norm_min_ >
                 CALIBRATION_ACCEL_RANGE_MPS2;
    for (size_t axis = 0; axis < 3; ++axis)
        moved = moved || calibration_gyro_max_[axis] - calibration_gyro_min_[axis] >
                             CALIBRATION_GYRO_RANGE_RADPS;
    if (moved)
        return RestartCalibration("disturbance detected");
    if (averaging_sample_count < CALIBRATION_AVERAGING_SAMPLE_COUNT)
        return false;

    const float inverse_sample_count = 1.0f / static_cast<float>(CALIBRATION_AVERAGING_SAMPLE_COUNT);
    const float mean_accel_norm = calibration_accel_norm_sum_ * inverse_sample_count;
    if (mean_accel_norm < 9.3f || mean_accel_norm > 10.3f)
        return RestartCalibration("gravity magnitude out of range");
    for (size_t axis = 0; axis < 3; ++axis)
        gyro_offset_radps_[axis] = calibration_gyro_sum_[axis] * inverse_sample_count;
    accel_scale_ = GRAVITY_ACCELERATION / mean_accel_norm;
    calibrated_ = true;
    elog_info("BMI088", "Calibrated! restart count: %u, gyro offset: %.6f %.6f %.6f rad/s", calibration_restart_count_, gyro_offset_radps_[0], gyro_offset_radps_[1], gyro_offset_radps_[2]);
    for (size_t axis = 0; axis < 3; ++axis)
    {
        gyro_radps_[axis] = raw_gyro_radps_[axis] - gyro_offset_radps_[axis];
        accel_mps2_[axis] = raw_accel_mps2_[axis] * accel_scale_;
    }
    return true;
}

bool BMI088::RestartCalibration(const char* reason)
{
    ResetCalibrationWindow();
    ++calibration_restart_count_;
    if (calibration_log_cooldown_ == 0)
    {
        elog_warn("BMI088", "Calibration restarted: %s, restart count: %u", reason, calibration_restart_count_);
        calibration_log_cooldown_ = CALIBRATION_WARN_INTERVAL_SAMPLES;
    }
    return false;
}

void BMI088::ResetCalibrationWindow()
{
    std::memset(calibration_gyro_sum_, 0, sizeof(calibration_gyro_sum_));
    std::memset(calibration_gyro_min_, 0, sizeof(calibration_gyro_min_));
    std::memset(calibration_gyro_max_, 0, sizeof(calibration_gyro_max_));
    calibration_accel_norm_sum_ = 0.0f;
    calibration_accel_norm_min_ = 0.0f;
    calibration_accel_norm_max_ = 0.0f;
    calibration_sample_count_ = 0;
}

bool BMI088::CalculateAttitude(uint32_t sample_cycle)
{
    uint32_t start_cycle = DWT->CYCCNT;
    bool success = false;
    if (!attitude_filter_.Initialized() || last_fusion_cycle_ == 0)
    {
        constexpr uint32_t INITIAL_ACCEL_SAMPLE_COUNT = 100;
        if (initial_accel_sample_count_ < INITIAL_ACCEL_SAMPLE_COUNT)
        {
            for (size_t axis = 0; axis < 3; ++axis)
                initial_accel_sum_mps2_[axis] += accel_mps2_[axis];
            ++initial_accel_sample_count_;
        }
        if (initial_accel_sample_count_ < INITIAL_ACCEL_SAMPLE_COUNT)
            return false;

        float initial_accel_mps2[3]{};
        for (size_t axis = 0; axis < 3; ++axis)
            initial_accel_mps2[axis] = initial_accel_sum_mps2_[axis] /
                                       static_cast<float>(INITIAL_ACCEL_SAMPLE_COUNT);
        success = attitude_filter_.Init(initial_accel_mps2);
        fusion_delta_time_s_ = 0.0f;
    }
    else
    {
        fusion_delta_time_s_ = static_cast<float>(sample_cycle - last_fusion_cycle_) /
                               static_cast<float>(SystemCoreClock);
        success = attitude_filter_.Update(gyro_radps_, accel_mps2_, fusion_delta_time_s_);
    }
    if (!success)
    {
        attitude_filter_.Reset();
        last_fusion_cycle_ = 0;
        fusion_delta_time_s_ = 0.0f;
        return false;
    }

    last_fusion_cycle_ = sample_cycle;
    uint32_t cycles_per_microsecond = SystemCoreClock / 1000000U;
    diagnostic_data.calculating_time_us =
        cycles_per_microsecond == 0 ? 0.0f : static_cast<float>(DWT->CYCCNT - start_cycle) / static_cast<float>(cycles_per_microsecond);
    return true;
}

void BMI088::PublishData(uint32_t now_ms)
{
    const QuaternionEKFResult& result = attitude_filter_.GetResult();
    float linear_accel_body[3]{};

    for (size_t axis = 0; axis < 3; ++axis)
    {
        diagnostic_data.original_accel_mps2[axis] = raw_accel_mps2_[axis];
        diagnostic_data.original_gyro_radps[axis] = raw_gyro_radps_[axis];
        diagnostic_data.gyro_bias_radps[axis] = result.gyro_bias_radps[axis];
        diagnostic_data.accel_orientation_cosine_rad[axis] = result.orientation_cosine_rad[axis];
        if (fusion_delta_time_s_ > 0.0f)
        {
            constexpr float GYRO_DERIVATIVE_LPF_TIME_CONSTANT_S = 0.009f;
            gyro_derivative_radps2_[axis] =
                (gyro_radps_[axis] - last_gyro_radps_[axis]) /
                    (GYRO_DERIVATIVE_LPF_TIME_CONSTANT_S + fusion_delta_time_s_) +
                gyro_derivative_radps2_[axis] * GYRO_DERIVATIVE_LPF_TIME_CONSTANT_S /
                    (GYRO_DERIVATIVE_LPF_TIME_CONSTANT_S + fusion_delta_time_s_);
        }
        last_gyro_radps_[axis] = gyro_radps_[axis];
        diagnostic_data.gyro_derivative_radps2[axis] = gyro_derivative_radps2_[axis];

        // R^T * [0, 0, -g]为机体系重力补偿项。
        linear_accel_body[axis] =
            accel_mps2_[axis] - GRAVITY_ACCELERATION * result.rotation_matrix[2][axis];
        if (fusion_delta_time_s_ > 0.0f)
        {
            constexpr float MOTION_ACCEL_LPF_TIME_CONSTANT_S = 0.0085f;
            motion_accel_body_mps2_[axis] =
                linear_accel_body[axis] * fusion_delta_time_s_ /
                    (MOTION_ACCEL_LPF_TIME_CONSTANT_S + fusion_delta_time_s_) +
                motion_accel_body_mps2_[axis] * MOTION_ACCEL_LPF_TIME_CONSTANT_S /
                    (MOTION_ACCEL_LPF_TIME_CONSTANT_S + fusion_delta_time_s_);
        }
        diagnostic_data.motion_accel_body_mps2[axis] = motion_accel_body_mps2_[axis];
    }

    for (size_t row = 0; row < 3; ++row)
    {
        diagnostic_data.accel_odom_mps2[row] = 0.0f;
        diagnostic_data.gyro_odom_radps[row] = 0.0f;
        for (size_t column = 0; column < 3; ++column)
        {
            diagnostic_data.accel_odom_mps2[row] +=
                result.rotation_matrix[row][column] * motion_accel_body_mps2_[column];
            diagnostic_data.gyro_odom_radps[row] +=
                result.rotation_matrix[row][column] * gyro_radps_[column];
        }
    }
    diagnostic_data.accel_chi_square_loss = result.accel_chi_square_loss;
    diagnostic_data.yaw_total_angle_deg = result.yaw_total_angle_rad * RAD_TO_DEG;
    diagnostic_data.fusion_delta_time_s = fusion_delta_time_s_;
    diagnostic_data.accel_scale = accel_scale_;
    diagnostic_data.calibration_sample_count = calibration_sample_count_;
    diagnostic_data.calibration_restart_count = calibration_restart_count_;
    diagnostic_data.calibrated = calibrated_;
    for (size_t axis = 0; axis < 3; ++axis)
        diagnostic_data.gyro_offset_radps[axis] = gyro_offset_radps_[axis];

    // EKF内部的欧拉角为ZYX(航空)序，与框架约定的Z-X-Y内旋序不同(见Wiki/Standards/Conventions.md)。
    // 四元数本身与欧拉角分解顺序无关，故此处用框架四元数库按框架约定重新提取欧拉角，
    // 保证pitch∈[-90,90]、roll∈[-180,180]，且与AttitudeData::Transform等下游数据流自洽。
    const Quaternion attitude_quaternion(result.quaternion[0], result.quaternion[1], result.quaternion[2], result.quaternion[3]);
    const Vectorf<3> framework_euler_rad = attitude_quaternion.toEulerAngles();  // [roll, pitch, yaw] (rad)

    data = {
        .yaw = framework_euler_rad[2][0] * RAD_TO_DEG,
        .pitch = framework_euler_rad[1][0] * RAD_TO_DEG,
        .roll = framework_euler_rad[0][0] * RAD_TO_DEG,
        .gyr_X = gyro_radps_[0] * RAD_TO_DEG,
        .gyr_Y = gyro_radps_[1] * RAD_TO_DEG,
        .gyr_Z = gyro_radps_[2] * RAD_TO_DEG,
        .acc_X = accel_mps2_[0] / GRAVITY_ACCELERATION,
        .acc_Y = accel_mps2_[1] / GRAVITY_ACCELERATION,
        .acc_Z = accel_mps2_[2] / GRAVITY_ACCELERATION,
        .quat_W = result.quaternion[0],
        .quat_X = result.quaternion[1],
        .quat_Y = result.quaternion[2],
        .quat_Z = result.quaternion[3],
    };
    if (transform_func != nullptr)
        data = (*transform_func)(data);
    imu_data_out.write(data);

    Plot_Set("BMI088", {
                           data.yaw,
                           data.pitch,
                           data.roll,
                           diagnostic_data.accel_odom_mps2[0],
                           diagnostic_data.accel_odom_mps2[1],
                           diagnostic_data.accel_odom_mps2[2],
                           static_cast<float>(now_ms) * 0.001f,
                       });
}

bool BMI088::ParseAccel()
{
    if (payload_length_ != 6)
        return false;

    uint8_t bytes[6]{};
    for (size_t index = 0; index < sizeof(bytes); ++index)
        bytes[index] = ReadPayloadByte(index);

    constexpr float ACCEL_SCALE = 6.0f * GRAVITY_ACCELERATION / 32768.0f;
    for (size_t axis = 0; axis < 3; ++axis)
        raw_accel_mps2_[axis] = static_cast<float>(DecodeInt16(&bytes[axis * 2])) * ACCEL_SCALE;
    return true;
}

bool BMI088::ParseGyro()
{
    if (payload_length_ != 6)
        return false;

    uint8_t bytes[6]{};
    for (size_t index = 0; index < sizeof(bytes); ++index)
        bytes[index] = ReadPayloadByte(index);

    constexpr float GYRO_SCALE = 2000.0f * DEG_TO_RAD / 32768.0f;
    for (size_t axis = 0; axis < 3; ++axis)
        raw_gyro_radps_[axis] = static_cast<float>(DecodeInt16(&bytes[axis * 2])) * GYRO_SCALE;
    return true;
}

void BMI088::ParseTemperature()
{
    if (payload_length_ != 2)
        return;

    int16_t raw_temperature = static_cast<int16_t>(
        (static_cast<uint16_t>(ReadPayloadByte(0)) << 3) | (ReadPayloadByte(1) >> 5)
    );
    if ((raw_temperature & 0x0400) != 0)
        raw_temperature -= 0x0800;
    diagnostic_data.temperature_celsius = 23.0f + static_cast<float>(raw_temperature) * 0.125f;
}

uint8_t BMI088::ReadPayloadByte(size_t index) const
{
    assert(index < payload_length_);
    assert(payload_offset_ + index < sizeof(rx_buffer_));
    return rx_buffer_[payload_offset_ + index];
}

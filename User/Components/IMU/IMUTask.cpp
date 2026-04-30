#include "IMUTask.h"
#include "board_params.h"
#include "monitor_params.h"
#include "BSP/Memory/dma_memory.h"

#include <string.h>
#include <algorithm>

#include "core_cm7.h"

namespace
{
    constexpr float kImuHeader1 = 0x5A;
    constexpr float kImuHeader2 = 0xA5;
    constexpr float kImuTag = 0x91U;
    constexpr float kImuPayloadLength = 76U;
    constexpr size_t kImuDmaBufferLen = DMA_BUFFER_SIZE(IMU_RX_LEN);

    uint8_t s_imu_rx_dma_buffer[kImuDmaBufferLen] DMA_BUFFER_SECTION;
}  // namespace

IMU IMU::imu;

IMU::IMU()
{
    uart_handle = nullptr;

    memset(rx_data_copy, 0, sizeof(rx_data_copy));

    rx_available = false;
    last_rx_tick = 0U;
    last_reset_tick = 0U;
    online_flag = false;

    memset(&Data, 0, sizeof(Data));
    memset(&ProcessedData, 0, sizeof(ProcessedData));
}

void IMU::Init(UART_HandleTypeDef* uart)
{
    uart_handle = uart;

    rx_available = false;
    last_rx_tick = HAL_GetTick();
    last_reset_tick = 0U;
    online_flag = false;

    memset(&Data, 0, sizeof(Data));
    memset(&ProcessedData, 0, sizeof(ProcessedData));
    memset(rx_data_copy, 0, sizeof(rx_data_copy));
    memset(s_imu_rx_dma_buffer, 0, sizeof(s_imu_rx_dma_buffer));
    StartReceive();
}

void IMU::StartReceive()
{
    RestartReceive();
}

void IMU::Reset()
{
    rx_available = false;
    online_flag = false;
    last_rx_tick = HAL_GetTick();
    last_reset_tick = HAL_GetTick();

    RestartReceive();
}

void IMU::RestartReceive()
{
    if (uart_handle == nullptr)
    {
        return;
    }

    (void)HAL_UART_AbortReceive(uart_handle);

    SCB_CleanDCache_by_Addr((uint32_t*)s_imu_rx_dma_buffer, sizeof(s_imu_rx_dma_buffer));

    if (HAL_UART_Receive_DMA(uart_handle, s_imu_rx_dma_buffer, IMU_RX_LEN) != HAL_OK)
    {
        Error_Handler();
    }
}

void IMU::UartRxCpltCallback()
{
    SCB_InvalidateDCache_by_Addr((uint32_t*)s_imu_rx_dma_buffer, sizeof(s_imu_rx_dma_buffer));
    memcpy(rx_data_copy, s_imu_rx_dma_buffer, sizeof(rx_data_copy));

    rx_available = true;
    last_rx_tick = HAL_GetTick();

    RestartReceive();
}

void IMU::Service(uint32_t now_ms)
{
    if (rx_available)
    {
        rx_available = false;

        if (ProcessFrame(rx_data_copy))
        {
            online_flag = true;
            last_rx_tick = now_ms;
        }
    }

    if ((now_ms - last_rx_tick) > IMU_WATCHDOG_TIMEOUT_MS)
    {
        online_flag = false;

        if ((now_ms - last_reset_tick) > IMU_WATCHDOG_TIMEOUT_MS)
        {
            Reset();
        }
    }
}

bool IMU::ProcessFrame(const uint8_t* data)
{
    if (data == nullptr)
    {
        return false;
    }

    const IMU_HI91_t* frame = (const IMU_HI91_t*)data;

    const bool header_ok =
        (frame->frame_header_1 == kImuHeader1) &&
        (frame->frame_header_2 == kImuHeader2);

    const bool length_ok = (frame->payload_length == kImuPayloadLength);
    const bool tag_ok = (frame->tag == kImuTag);

    if (!(header_ok && length_ok && tag_ok))
    {
        return false;
    }

    uint16_t actual_crc16 = 0U;
    IMU_CRC16_Update(&actual_crc16, data, 4U);
    IMU_CRC16_Update(&actual_crc16, data + 6U, frame->payload_length);

    if (actual_crc16 != frame->crc16)
    {
        return false;
    }

    memcpy(&Data, data, IMU_RX_LEN);
    ProcessData();

    return true;
}
void IMU::ProcessData()
{
    ProcessedData.ax = Data.acc_b_X;
    ProcessedData.ay = Data.acc_b_Y;
    ProcessedData.az = Data.acc_b_Z;

    ProcessedData.wx = Data.gyr_b_X;
    ProcessedData.wy = Data.gyr_b_Y;
    ProcessedData.wz = Data.gyr_b_Z;

    ProcessedData.rol = Data.roll;
    ProcessedData.pit = Data.pitch;
    ProcessedData.yaw = Data.yaw;

    ProcessedData.negative_wx = -ProcessedData.wx;
    ProcessedData.negative_wy = -ProcessedData.wy;
    ProcessedData.negative_wz = -ProcessedData.wz;

    ProcessedData.negative_rol = -ProcessedData.rol;
    ProcessedData.negative_pit = -ProcessedData.pit;
    ProcessedData.negative_yaw = -ProcessedData.yaw;
}

bool IMU::Online() const
{
    return online_flag;
}

const imu_t& IMU::GetData() const
{
    return ProcessedData;
}

const float* IMU::GetpData(ImuDataName_e data_name) const
{
    switch (data_name)
    {
        case IMU_DATA_WX:
            return &ProcessedData.wx;
        case IMU_DATA_WY:
            return &ProcessedData.wy;
        case IMU_DATA_WZ:
            return &ProcessedData.wz;
        case IMU_DATA_ROL:
            return &ProcessedData.rol;
        case IMU_DATA_PIT:
            return &ProcessedData.pit;
        case IMU_DATA_YAW:
            return &ProcessedData.yaw;
        case IMU_DATA_NEGATIVE_WX:
            return &ProcessedData.negative_wx;
        case IMU_DATA_NEGATIVE_WY:
            return &ProcessedData.negative_wy;
        case IMU_DATA_NEGATIVE_WZ:
            return &ProcessedData.negative_wz;
        case IMU_DATA_NEGATIVE_ROL:
            return &ProcessedData.negative_rol;
        case IMU_DATA_NEGATIVE_PIT:
            return &ProcessedData.negative_pit;
        case IMU_DATA_NEGATIVE_YAW:
            return &ProcessedData.negative_yaw;
        default:
            return nullptr;
    }
}

void IMU_CRC16_Update(uint16_t* current_crc, const uint8_t* src, uint32_t length_in_bytes)
{
    uint32_t crc = *current_crc;

    for (uint32_t j = 0; j < length_in_bytes; ++j)
    {
        crc ^= ((uint32_t)src[j] << 8);

        for (uint32_t i = 0; i < 8; ++i)
        {
            uint32_t temp = crc << 1;
            if (crc & 0x8000U)
            {
                temp ^= 0x1021U;
            }
            crc = temp;
        }
    }

    *current_crc = (uint16_t)crc;
}

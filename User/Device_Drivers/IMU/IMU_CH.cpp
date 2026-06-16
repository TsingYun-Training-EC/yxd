#include "IMU_CH.h"

#include <cstring>
#include "elog.h"
#include "Driver_math.h"

void IMU_CH::Init()
{
    receiver.uart_id = uart_id;
    receiver.receive_length = sizeof(IMU_HI91_t);
    receiver.use_idle_receive = false;
    receiver.watchdog_timeout = 100;
    receiver.Init();
}

void IMU_CH::Service(uint32_t now_ms)
{
    receiver.Handle();

    if (size_t length = receiver.Available())
    {
        if (Validate(receiver.Data(), length))
        {
            std::memcpy(&raw_data, receiver.Data(), sizeof(IMU_HI91_t));
            last_received_time = now_ms;

            data = {
                .yaw = Math_Wrap_Angle_Deg(raw_data.yaw),
                .pitch = raw_data.pitch,
                .roll = raw_data.roll,
                .gyr_X = raw_data.gyr_b_X,
                .gyr_Y = raw_data.gyr_b_Y,
                .gyr_Z = raw_data.gyr_b_Z,
                .acc_X = raw_data.acc_b_X,
                .acc_Y = raw_data.acc_b_Y,
                .acc_Z = raw_data.acc_b_Z,
                .quat_W = raw_data.quat_W,
                .quat_X = raw_data.quat_X,
                .quat_Y = raw_data.quat_Y,
                .quat_Z = raw_data.quat_Z
            };

            if (transform_func != nullptr)
            {
                data = (*transform_func)(data);
            }

            imu_data_out.setExpiry(10);
            imu_data_out.write(data);
        }

        receiver.ConsumeData();
    }
}

bool IMU_CH::HealthCheck()
{
    constexpr uint32_t OFFLINE_THRESHOLD = 1000;

    if (HAL_GetTick() - last_received_time > OFFLINE_THRESHOLD)
    {
        if (!receiver.Online())
        {
            elog_warn("IMU_CH", "IMU on UART%d offline: UART no Rx", uart_id);
        }
        else
        {
            elog_warn("IMU_CH", "IMU on UART%d offline: data format error", uart_id);
        }

        return false;
    }

    return true;
}

TaskPara IMU_CH::GetTaskPara()
{
    return {
        .period_ms = 1,
        .stack_words = 256,
        .priority = kPriorityHardRealtime
    };
}

bool IMU_CH::Validate(const uint8_t* data, size_t length)
{
    if (length != sizeof(IMU_HI91_t))
        return false;

    auto* frame = (IMU_HI91_t*)data;
    bool header_ok = frame->frame_header_1 == 0x5A && frame->frame_header_2 == 0xA5;
    bool format_ok = frame->payload_length == 76 && frame->tag == 0x91;
    if (!(header_ok && format_ok))
        return false;

    uint16_t crc16 = 0;
    IMU_CRC16_Update(&crc16, data, 4);
    IMU_CRC16_Update(&crc16, data + 6, frame->payload_length);
    bool crc16_ok = frame->CRC16 == crc16;

    return crc16_ok;
}

void IMU_CH::IMU_CRC16_Update(uint16_t* currentCrc, const uint8_t* src, uint32_t lengthInBytes)
{
    uint32_t crc = *currentCrc;
    uint32_t j;
    for (j = 0; j < lengthInBytes; ++j)
    {
        uint32_t i;
        uint32_t byte = src[j];
        crc ^= byte << 8;
        for (i = 0; i < 8; ++i)
        {
            uint32_t temp = crc << 1;
            if (crc & 0x8000)
            {
                temp ^= 0x1021;
            }
            crc = temp;
        }
    }
    *currentCrc = crc;
}

#include "VisionProtocol.h"

#include <cstring>
#include <cstdint>
#include "UartSender.h"

uint16_t Vision_CRC16_Modbus(const uint8_t* data, size_t length)
{
    uint16_t crc = 0xFFFF;

    for (size_t i = 0; i < length; i++)
    {
        crc ^= data[i];
        for (int j = 0; j < 8; j++)
        {
            if (crc & 0x0001)
            {
                crc = (crc >> 1) ^ 0xA001;
            }
            else
            {
                crc = crc >> 1;
            }
        }
    }

    return crc;
}

size_t VisionFrameConstruct(const void* data, size_t data_size, uint8_t* out_buffer)
{
    static constexpr uint8_t FRAME_HEADER_1 = 0xAA;
    static constexpr uint8_t FRAME_HEADER_2 = 0x55;

    out_buffer[0] = FRAME_HEADER_1;
    out_buffer[1] = FRAME_HEADER_2;
    out_buffer[2] = data_size;

    std::memcpy(&out_buffer[3], data, data_size);

    uint16_t CRC16_calc = Vision_CRC16_Modbus((const uint8_t*)data, data_size + 1);
    out_buffer[3 + data_size] = CRC16_calc;
    out_buffer[3 + data_size + 1] = CRC16_calc >> 8;

    return 3 + data_size + 2;
}

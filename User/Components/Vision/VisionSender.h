#ifndef VISION_SENDER_H
#define VISION_SENDER_H

#include <cstring>
#include <cstdint>
#include "UartSender.h"

/**
 * @brief 视觉通信发送
 * @tparam TDataStruct 通信数据格式 (记得加__packed)
 */
template<typename TDataStruct>
class VisionSender
{
private:
    /**
     * @brief 视觉通信帧格式定义
     */
    struct __packed DataFrame_t
    {
        uint8_t header_1;
        uint8_t header_2;
        uint8_t payload_length;
        TDataStruct data;
        uint8_t CRC16_least;
        uint8_t CRC16_most;
    };

    constexpr uint8_t FRAME_HEADER_1 = 0xAA;
    constexpr uint8_t FRAME_HEADER_2 = 0x55;

private:
    UartSender sender{};
    DataFrame_t frame{};

public:
    uint32_t uart_id = 0;
    uint32_t send_duration = 0;

    bool enabled = false;

    TDataStruct data{};

public:
    void Init(uint32_t uart_id, uint32_t send_duration)
    {
        this->uart_id = uart_id;
        this->send_duration = send_duration;

        sender.Init(uart_id, sizeof(DataFrame_t), send_duration);

        enabled = true;
    }

    void Service(uint32_t)
    {
        if (!enabled)
            return;

        frame.header_1 = FRAME_HEADER_1;
        frame.header_2 = FRAME_HEADER_2;
        frame.payload_length = sizeof(DataFrame_t);
        frame.data = data;

        const uint8_t* payload_begin = (const uint8_t*)&frame.payload_length;
        uint16_t CRC16_calc = CRC16_Modbus(payload_begin, sizeof(TDataStruct) + 1);
        frame.CRC16_most = CRC16_calc >> 8;
        frame.CRC16_least = CRC16_calc;

        sender.WriteData(frame, sizeof(DataFrame_t));
    }

private:
    static uint16_t CRC16_Modbus(const uint8_t* data, size_t length)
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
};

#endif // VISION_SENDER_H

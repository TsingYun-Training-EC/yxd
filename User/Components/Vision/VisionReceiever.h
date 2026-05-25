#ifndef VISION_RECEIVER_H
#define VISION_RECEIVER_H

#include <cstring>
#include <cstdint>
#include "UartReceiver.h"
#include "Buffer.h"

/**
 * @brief 视觉通信接收
 * @tparam TDataStruct 通信数据格式 (记得加__packed)
 */
template<typename TDataStruct>
class VisionReceiver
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

    constexpr uint8_t FRAME_HEADER_PATTERN[] = {FRAME_HEADER_1, FRAME_HEADER_2};

    constexpr uint32_t WATCHDOG_TIMEOUT = 500;

private:
    UartReceiver receiver{};
    Buffer buffer{sizeof(DataFrame_t) * 4};

    uint32_t watchdog_cnt = 0;
    bool online = false;

public:
    TDataStruct data{};

public:
    void Init(uint16_t uart_id)
    {
        receiver.Init(uart_id, sizeof(DataFrame_t), true, WATCHDOG_TIMEOUT);
        buffer.clear();
    }

    void Reset()
    {
        receiver.Reset();
        buffer.clear();
        online = false;
        watchdog_cnt = 0;
    }

    void Service(uint32_t)
    {
        watchdog_cnt++;

        receiver.Handle();
        if (size_t receive_length = receiver.Available())
        {
            buffer.add(receiver.Data(), receive_length);
            receiver.ConsumeData();
        }

        while (buffer.available())
        {
            if (buffer.matches(FRAME_HEADER_PATTERN, 2))
            {
                if (buffer.available() < sizeof(DataFrame_t))
                    break;

                bool process_ok = ProcessFrame();
                if (process_ok)
                {
                    buffer.consume(sizeof(DataFrame_t));

                    watchdog_cnt = 0;
                    online = true;

                    continue;
                }
            }

            buffer.consume(1);
        }

        if (watchdog_cnt > WATCHDOG_TIMEOUT)
        {
            Reset();
        }
    }

    bool Online() const
    {
        return online;
    }

private:
    bool ProcessFrame()
    {
        const auto* frame = (DataFrame_t*)buffer.data();

        bool header_ok = frame->header_1 == FRAME_HEADER_1 && frame->header_2 == FRAME_HEADER_2;
        bool length_ok = frame->payload_length == sizeof(TDataStruct);

        const uint8_t* payload_begin = (const uint8_t*)&frame->payload_length;
        uint16_t CRC16_expected = CRC16_Modbus(payload_begin, sizeof(TDataStruct) + 1);
        uint16_t CRC16_read = (uint16_t)frame->CRC16_most << 8 | (uint16_t)frame->CRC16_least;
        bool CRC16_ok = CRC16_expected == CRC16_read;

        if (!(header_ok && length_ok && CRC16_ok))
            return false;

        data = frame->data;

        return true;
    }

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

#endif  // VISION_RECEIVER_H

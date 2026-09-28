#ifndef VISION_H
#define VISION_H

#include <cstring>
#include <cstdint>
#include "UartReceiver.h"
#include "Buffer.h"
#include "elog.h"
#include "FreqCounter.h"

uint16_t Vision_CRC16_Modbus(const uint8_t* data, size_t length);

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

    static constexpr uint8_t FRAME_HEADER_1 = 0xAA;
    static constexpr uint8_t FRAME_HEADER_2 = 0x55;

    static constexpr uint8_t FRAME_HEADER_PATTERN[] = {FRAME_HEADER_1, FRAME_HEADER_2};

    static constexpr uint32_t WATCHDOG_TIMEOUT = 500;

private:
    Buffer buffer{};

    uint32_t watchdog_cnt = 0;
    bool online = false;

    uint32_t last_log_time = UINT32_MAX;
    uint32_t last_report_time = UINT32_MAX;

    FreqCounter freq_counter{};

public:
    TDataStruct data{};

public:
    void Init()
    {
        buffer.init(sizeof(DataFrame_t) * 4);
        buffer.clear();
    }

    void Reset()
    {
        buffer.clear();
        online = false;
        watchdog_cnt = 0;
    }

    void DataReceived(const uint8_t* data, size_t data_size)
    {
        buffer.add(data, data_size);
    }

    void Service(uint32_t now_ms)
    {
        watchdog_cnt++;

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

        if (last_log_time == UINT32_MAX || now_ms - last_log_time >= 1000)
        {
            last_log_time = now_ms;
            elog_verbose("Vision", "Vision Rx freq: %.2f frames/s", freq_counter.frequency());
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
        if (!header_ok)
            return false;

        bool length_ok = frame->payload_length == sizeof(TDataStruct);
        if (!length_ok)
        {
            if (DoErrorReport())
                elog_warn("Vision", "Vision Rx payload length error: expected=%d, got=%d", (int)sizeof(TDataStruct), (int)frame->payload_length);

            return false;
        }

        const uint8_t* payload_begin = (const uint8_t*)&frame->payload_length;
        uint16_t CRC16_expected = Vision_CRC16_Modbus(payload_begin, sizeof(TDataStruct) + 1);
        uint16_t CRC16_read = (uint16_t)frame->CRC16_most << 8 | (uint16_t)frame->CRC16_least;
        bool CRC16_ok = CRC16_expected == CRC16_read;
        if (!CRC16_ok)
        {
            if (DoErrorReport())
                elog_warn("Vision", "Vision Rx CRC16 error: calc=0x%04X, got=0x%04X", (int)CRC16_expected, (int)CRC16_read);

            return false;
        }

        data = frame->data;

        freq_counter.trigger();
        return true;
    }

    bool DoErrorReport()
    {
        if (last_report_time == UINT32_MAX || HAL_GetTick() - last_report_time >= 1000)
        {
            last_report_time = HAL_GetTick();
            return true;
        }
        else
        {
            return false;
        }
    }
};

size_t VisionFrameConstruct(const void* data, size_t data_size, uint8_t* out_buffer);

#endif  // VISION_H

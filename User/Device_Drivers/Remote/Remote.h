#ifndef REMOTE_H
#define REMOTE_H

#include "Remote_Data.h"
#include "Messaging.h"
#include "UartReceiver.h"
#include "Task_Para.h"

/**
 * @brief WFLY遥控器数据帧格式
 */
struct __packed Remote_Raw_t
{
    uint8_t frame_start;
    uint16_t ch_1 : 11;
    uint16_t ch_2 : 11;
    uint16_t ch_3 : 11;
    uint16_t ch_4 : 11;
    uint16_t ch_5 : 11;
    uint16_t ch_6 : 11;
    uint16_t ch_7 : 11;
    uint16_t ch_8 : 11;
    uint16_t ch_9 : 11;
    uint16_t ch_10 : 11;
    uint16_t ch_11 : 11;
    uint16_t ch_12 : 11;
    uint16_t ch_13 : 11;
    uint16_t ch_14 : 11;
    uint16_t ch_15 : 11;
    uint16_t ch_16 : 11;
    uint8_t data_flag;
    uint8_t frame_end;
};

/**
 * @brief WFLY遥控器驱动
 */
class Remote
{
public:
    uint32_t uart_id = 0;              // UART编号
    uint32_t watchdog_timeout = 1000;  // 看门狗超时时间 (ms)

    Output<Remote_Data_t> remote_data_out{};  // 遥控器数据输出
    Remote_Data_t data{};                     // 遥控器数据

private:
    UartReceiver receiver{};
    uint32_t last_received_time = 0;
    uint32_t reset_cd = 0;

public:
    void Init();

    void Service(uint32_t now_ms);

    bool HealthCheck();

    bool Online() const;

    static TaskPara GetTaskPara();

private:
    static bool Validate(const uint8_t* data, size_t length);

    static bool Parse(const uint8_t* data, Remote_Data_t& data_buf);

    static bool Parse_Joystick(uint16_t ch_value, float* result);

    static bool Parse_Switch(uint16_t ch_value, RemoteSwitch* result);

    static constexpr int16_t CHANNEL_MIN = 0x141;
    static constexpr int16_t CHANNEL_MAX = 0x67F;
    static constexpr int16_t CHANNEL_MID = (CHANNEL_MIN + CHANNEL_MAX) / 2;
};

#endif  // REMOTE_H

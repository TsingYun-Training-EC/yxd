#include "Remote.h"

#include "elog.h"

void Remote::Init()
{
    receiver.uart_id = uart_id;
    receiver.receive_length = 25;
    receiver.use_idle_receive = false;
    receiver.watchdog_timeout = UINT32_MAX;
    receiver.Init();
}

void Remote::Service(uint32_t now_ms)
{
    receiver.Handle();

    if (size_t length = receiver.Available())
    {
        if (!Validate(receiver.Data(), length))
            goto cleanup;

        Remote_Data_t data_tmp;
        if (!Parse(receiver.Data(), data_tmp))
            goto cleanup;

        data = data_tmp;

        remote_data_out.setExpiry(watchdog_timeout);
        remote_data_out.write(data);
        last_received_time = now_ms;

    cleanup:
        receiver.ConsumeData();
    }

    if (!Online())
    {
        if (reset_cd > 0)
            reset_cd--;

        if (reset_cd == 0)
        {
            receiver.Reset();
            reset_cd = watchdog_timeout;
        }
    }
    else
    {
        reset_cd = 0;
    }
}

bool Remote::HealthCheck()
{
    if (!Online())
    {
        if (!receiver.Online())
        {
            elog_warn("Remote", "Remote offline: UART no Rx");
        }
        else
        {
            elog_warn("Remote", "Remote offline: data format error");
        }

        return false;
    }

    return true;
}

bool Remote::Online() const
{
    return HAL_GetTick() - last_received_time <= watchdog_timeout;
}

TaskPara Remote::GetTaskPara()
{
    return {
        .period_ms = 1,
        .stack_words = 512,
        .priority = kPriorityControl,
    };
}

bool Remote::Validate(const uint8_t* data, size_t length)
{
    if (length != 25)
    {
        return false;
    }

    const auto* frame = (Remote_Raw_t*)data;
    // 测试发现遥控器的帧格式并非严格满足S.BUS协议
    // bool format_ok = frame->frame_start == 0x0F && frame->frame_end == 0x00;
    bool format_ok = true;
    return format_ok;
}

bool Remote::Parse(const uint8_t* data, Remote_Data_t& data_buf)
{
    const auto* frame = (Remote_Raw_t*)data;
    bool success = true;

    success &= Parse_Joystick(frame->ch_1, &data_buf.joystick_L_Y);
    success &= Parse_Joystick(frame->ch_2, &data_buf.joystick_L_X);
    success &= Parse_Joystick(frame->ch_3, &data_buf.joystick_R_Y);
    success &= Parse_Joystick(frame->ch_4, &data_buf.joystick_R_X);
    success &= Parse_Switch(frame->ch_5, &data_buf.SA);
    success &= Parse_Switch(frame->ch_6, &data_buf.SB);
    success &= Parse_Switch(frame->ch_7, &data_buf.SC);
    success &= Parse_Switch(frame->ch_8, &data_buf.SD);
    success &= Parse_Switch(frame->ch_9, &data_buf.SE);
    success &= Parse_Switch(frame->ch_10, &data_buf.SF);
    success &= Parse_Switch(frame->ch_11, &data_buf.SG);
    success &= Parse_Switch(frame->ch_12, &data_buf.SH);
    success &= Parse_Joystick(frame->ch_13, &data_buf.reserved_1);
    success &= Parse_Joystick(frame->ch_14, &data_buf.reserved_2);
    // success &= Parse_Joystick(frame->ch_15, &data_buf.reserved_3);
    // success &= Parse_Joystick(frame->ch_16, &data_buf.reserved_4);
    data_buf.reserved_3 = data_buf.reserved_4 = 0.0f;

    return success;
}

bool Remote::Parse_Joystick(uint16_t ch_value, float* result)
{
    if (!(CHANNEL_MIN <= ch_value && ch_value <= CHANNEL_MAX))
    {
        *result = 0.0f;
        return false;
    }

    float k = (float)(ch_value - CHANNEL_MID) / (float)(CHANNEL_MAX - CHANNEL_MID);
    *result = k * 100.0f;
    return true;
}

bool Remote::Parse_Switch(uint16_t ch_value, RemoteSwitch* result)
{
    switch (ch_value)
    {
        case CHANNEL_MIN:
            *result = RemoteSwitch::Low;
            return true;

        case CHANNEL_MID:
            *result = RemoteSwitch::Mid;
            return true;

        case CHANNEL_MAX:
            *result = RemoteSwitch::High;
            return true;

        default:
            *result = RemoteSwitch::None;
            return false;
    }
}

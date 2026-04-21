#include "RemoteTask.h"
#include "monitor_params.h"
Remote Remote::remote;

Remote::Remote()
{
    uart_handle = nullptr;

    memset(rc_data, 0, sizeof(rc_data));
    memset(rc_data_copy, 0, sizeof(rc_data_copy));
    memset(channels, 0, sizeof(channels));
    memset(&data, 0, sizeof(data));

    rx_available = false;
    last_rx_tick = 0U;
    last_reset_tick = 0U;
    online_flag = false;

    frame_lost = false;
    fail_safe = false;
    data_available_flag = false;
}

void Remote::Init(UART_HandleTypeDef *uart)
{
    uart_handle = uart;

    memset(rc_data, 0, sizeof(rc_data));
    memset(rc_data_copy, 0, sizeof(rc_data_copy));
    memset(channels, 0, sizeof(channels));
    memset(&data, 0, sizeof(data));

    rx_available = false;
    last_rx_tick = HAL_GetTick();
    last_reset_tick = 0U;
    online_flag = false;

    frame_lost = false;
    fail_safe = false;
    data_available_flag = false;
    StartReceive();
}

void Remote::StartReceive()
{
    RestartReceive();
}

void Remote::Reset()
{
    rx_available = false;
    online_flag = false;

    frame_lost = false;
    fail_safe = false;
    data_available_flag = false;

    last_rx_tick = HAL_GetTick();
    last_reset_tick = last_rx_tick;

    RestartReceive();
}

void Remote::RestartReceive()
{
    if (uart_handle == nullptr)
    {
        return;
    }

    (void)HAL_UART_AbortReceive(uart_handle);

    if (HAL_UART_Receive_IT(uart_handle, rc_data, REMOTE_RX_LEN) != HAL_OK)
    {
        Error_Handler();
    }
}

void Remote::UartRxCpltCallback()
{
    memcpy(rc_data_copy, rc_data, sizeof(rc_data));

    rx_available = true;
    last_rx_tick = HAL_GetTick();

    RestartReceive();
}

void Remote::Service(uint32_t now_ms)
{
    if (rx_available)
    {
        rx_available = false;

        if (ProcessFrame(rc_data_copy))
        {
            ProcessRemoteData();
            online_flag = true;
            last_rx_tick = now_ms;
        }
        else
        {
            data_available_flag = false;
        }
    }

    if ((now_ms - last_rx_tick) > REMOTE_WATCHDOG_TIMEOUT_MS)
    {
        online_flag = false;
        data_available_flag = false;

        if ((now_ms - last_reset_tick) > REMOTE_WATCHDOG_TIMEOUT_MS)
        {
            Reset();
        }
    }
}

void Remote::Handle()
{
    Service(HAL_GetTick());
}

bool Remote::ProcessFrame(const uint8_t *buf)
{
    if (buf == nullptr)
    {
        return false;
    }

    const uint8_t data_head = buf[0];
    const uint8_t data_end = buf[24];

    // 先保留你老框架的校验逻辑
    if (!((data_head == 0x0F) && (data_end == 0x00)))
    {
        return false;
    }

    channels[0]  = ((int16_t)buf[1]  >> 0 | ((int16_t)buf[2]  << 8)) & 0x07FF;
    channels[1]  = ((int16_t)buf[2]  >> 3 | ((int16_t)buf[3]  << 5)) & 0x07FF;
    channels[2]  = ((int16_t)buf[3]  >> 6 | ((int16_t)buf[4]  << 2) | ((int16_t)buf[5]  << 10)) & 0x07FF;
    channels[3]  = ((int16_t)buf[5]  >> 1 | ((int16_t)buf[6]  << 7)) & 0x07FF;
    channels[4]  = ((int16_t)buf[6]  >> 4 | ((int16_t)buf[7]  << 4)) & 0x07FF;
    channels[5]  = ((int16_t)buf[7]  >> 7 | ((int16_t)buf[8]  << 1) | ((int16_t)buf[9]  << 9)) & 0x07FF;
    channels[6]  = ((int16_t)buf[9]  >> 2 | ((int16_t)buf[10] << 6)) & 0x07FF;
    channels[7]  = ((int16_t)buf[10] >> 5 | ((int16_t)buf[11] << 3)) & 0x07FF;
    channels[8]  = ((int16_t)buf[12] << 0 | ((int16_t)buf[13] << 8)) & 0x07FF;
    channels[9]  = ((int16_t)buf[13] >> 3 | ((int16_t)buf[14] << 5)) & 0x07FF;
    channels[10] = ((int16_t)buf[14] >> 6 | ((int16_t)buf[15] << 2) | ((int16_t)buf[16] << 10)) & 0x07FF;
    channels[11] = ((int16_t)buf[16] >> 1 | ((int16_t)buf[17] << 7)) & 0x07FF;
    channels[12] = ((int16_t)buf[17] >> 4 | ((int16_t)buf[18] << 4)) & 0x07FF;
    channels[13] = ((int16_t)buf[18] >> 7 | ((int16_t)buf[19] << 1) | ((int16_t)buf[20] << 9)) & 0x07FF;
    channels[14] = ((int16_t)buf[20] >> 2 | ((int16_t)buf[21] << 6)) & 0x07FF;
    channels[15] = ((int16_t)buf[21] >> 5 | ((int16_t)buf[22] << 3)) & 0x07FF;

    const uint8_t data_flag = buf[23];
    frame_lost = ((data_flag & (1U << 5)) != 0U);
    fail_safe = ((data_flag & (1U << 4)) != 0U);

    if (frame_lost || fail_safe)
    {
        return false;
    }

    return true;
}

void Remote::ProcessRemoteData()
{
    data_available_flag = true;

    data.Joystick_Left.Y  = ParseJoystickValue(channels[0]);
    data.Joystick_Left.X  = ParseJoystickValue(channels[1]);
    data.Joystick_Right.Y = ParseJoystickValue(channels[2]);
    data.Joystick_Right.X = ParseJoystickValue(channels[3]);

    data.Switch_A = ParseTripleSwitchValue(channels[4]);
    data.Switch_B = ParseTripleSwitchValue(channels[5]);
    data.Switch_C = ParseTripleSwitchValue(channels[6]);
    data.Switch_D = ParseTripleSwitchValue(channels[7]);
    data.Switch_E = ParseTripleSwitchValue(channels[8]);
    data.Switch_F = ParseBinarySwitchValue(channels[9]);
    data.Switch_G = ParseTripleSwitchValue(channels[10]);
    data.Switch_H = ParseBinarySwitchValue(channels[11]);

    data.Reserved_1 = ParseJoystickValue(channels[12]);
    data.Reserved_2 = ParseJoystickValue(channels[13]);
    data.Reserved_3 = ParseJoystickValue(channels[14]);
    data.Reserved_4 = ParseJoystickValue(channels[15]);
}

float Remote::ParseJoystickValue(int16_t raw_data)
{
    if (!(REMOTE_DATA_RAW_MIN <= raw_data && raw_data <= REMOTE_DATA_RAW_MAX))
    {
        data_available_flag = false;
        return 0.0f;
    }

    return (float)(raw_data - REMOTE_DATA_RAW_MID) /
           (float)(REMOTE_DATA_RAW_MAX - REMOTE_DATA_RAW_MID) *
           REMOTE_JOYSTICK_DATA_RANGE;
}

BinarySwitch_e Remote::ParseBinarySwitchValue(int16_t raw_data)
{
    switch (raw_data)
    {
    case REMOTE_DATA_RAW_MAX:
        return BINARY_SWITCH_HIGH;

    case REMOTE_DATA_RAW_MIN:
        return BINARY_SWITCH_LOW;

    default:
        data_available_flag = false;
        return BINARY_SWITCH_UNKNOWN;
    }
}

TripleSwitch_e Remote::ParseTripleSwitchValue(int16_t raw_data)
{
    switch (raw_data)
    {
    case REMOTE_DATA_RAW_MAX:
        return TRIPLE_SWITCH_HIGH;

    case REMOTE_DATA_RAW_MID:
        return TRIPLE_SWITCH_MID;

    case REMOTE_DATA_RAW_MIN:
        return TRIPLE_SWITCH_LOW;

    default:
        data_available_flag = false;
        return TRIPLE_SWITCH_UNKNOWN;
    }
}

bool Remote::Online() const
{
    return online_flag;
}

bool Remote::DataAvailable() const
{
    return data_available_flag;
}

const RemoteData_t *Remote::GetData() const
{
    return data_available_flag ? &data : nullptr;
}

void Remote::PackTransferData(uint8_t *buf)
{
    if (buf == nullptr)
    {
        return;
    }

    RemoteTransfer_t packet;
    memset(&packet, 0, sizeof(packet));

    if (data_available_flag)
    {
        packet.lx = (int16_t)data.Joystick_Left.X;
        packet.ly = (int16_t)data.Joystick_Left.Y;
        packet.rx = (int16_t)data.Joystick_Right.X;
        packet.ry = (int16_t)data.Joystick_Right.Y;

        packet.switches |= (uint16_t)(data.Switch_A & 0x03) << 0;
        packet.switches |= (uint16_t)(data.Switch_B & 0x03) << 2;
        packet.switches |= (uint16_t)(data.Switch_C & 0x03) << 4;
        packet.switches |= (uint16_t)(data.Switch_D & 0x03) << 6;
        packet.switches |= (uint16_t)(data.Switch_E & 0x03) << 8;
        packet.switches |= (uint16_t)(data.Switch_F & 0x03) << 10;
        packet.switches |= (uint16_t)(data.Switch_G & 0x03) << 12;
        packet.switches |= (uint16_t)(data.Switch_H & 0x03) << 14;

        packet.details |= 0x01U;
    }

    memcpy(buf, &packet, 12U);
}

void Remote::UnpackTransferData(uint8_t *buf)
{
    if (buf == nullptr)
    {
        return;
    }

    RemoteTransfer_t packet;
    memcpy(&packet, buf, 12U);

    if ((packet.details & 0x01U) != 0U)
    {
        data_available_flag = true;

        data.Joystick_Left.X = (float)packet.lx;
        data.Joystick_Left.Y = (float)packet.ly;
        data.Joystick_Right.X = (float)packet.rx;
        data.Joystick_Right.Y = (float)packet.ry;

        data.Switch_A = (TripleSwitch_e)((packet.switches >> 0)  & 0x03);
        data.Switch_B = (TripleSwitch_e)((packet.switches >> 2)  & 0x03);
        data.Switch_C = (TripleSwitch_e)((packet.switches >> 4)  & 0x03);
        data.Switch_D = (TripleSwitch_e)((packet.switches >> 6)  & 0x03);
        data.Switch_E = (TripleSwitch_e)((packet.switches >> 8)  & 0x03);
        data.Switch_F = (BinarySwitch_e)((packet.switches >> 10) & 0x03);
        data.Switch_G = (TripleSwitch_e)((packet.switches >> 12) & 0x03);
        data.Switch_H = (BinarySwitch_e)((packet.switches >> 14) & 0x03);

        online_flag = true;
        last_rx_tick = HAL_GetTick();
    }
    else
    {
        data_available_flag = false;
    }
}

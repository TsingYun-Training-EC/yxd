#include "JudgeRoute.h"

#include "Judge_Config.h"
#include "elog.h"
#include "official_Judge_Handler.h"
#include "cmsis_os2.h"

struct __packed JudgeFrameHeader
{
    uint8_t SOF;
    uint16_t data_length;
    uint8_t seq;
    uint8_t CRC8;
};

void JudgeRoute::Init()
{
    tx_sender.Init(uart_id, JUDGE_TX_MAX_LEN, 0);
    tx_buffer.init(JUDGE_TX_BUF_SIZE);

    rx_receiver.Init(uart_id, 256, true, 1000);
    rx_buffer.init(JUDGE_RX_BUF_SIZE);
}

void JudgeRoute::Service(uint32_t)
{
    Service_Tx();
    Service_Rx();
}

bool JudgeRoute::HealthCheck()
{
    bool ok = true;

    if (tx_buffer_overflow_flag)
    {
        elog_warn("Judge", "%s route Tx buffer overflow.", route_name);
        tx_buffer_overflow_flag = false;
        ok = false;
    }

    if (rx_buffer_overflow_flag)
    {
        elog_warn("Judge", "%s route Rx buffer overflow.", route_name);
        rx_buffer_overflow_flag = false;
        ok = false;
    }

    if (!Online())
    {
        elog_warn("Judge", "%s route Rx offline.", route_name);
        ok = false;
    }

    return ok;
}

#pragma region Tx Logic

void JudgeRoute::Service_Tx()
{
    // 调用回调，构造各帧数据
    for (int i = 0; i < tx_callback_count; i++)
    {
        auto& [cmd_id, callback] = tx_callbacks[i];
        auto [data_size, data] = (*callback)();
        if (data_size > 0 && data != nullptr)
        {
            bool success = Tx_ConstructFrame(cmd_id, data, data_size);
            if (!success)
                tx_buffer_overflow_flag = true;
        }
    }

    // 发送缓冲区中的数据
    tx_sender.Handle();
    if (tx_buffer.available() > 0 && !tx_sender.HasData())
    {
        size_t send_length = std::min(tx_buffer.available(), JUDGE_TX_MAX_LEN);
        tx_sender.WriteData(tx_buffer.data(), send_length);
        tx_buffer.consume(send_length);
    }
}

bool JudgeRoute::Tx_ConstructFrame(uint16_t cmd_id, const uint8_t* data, size_t data_size)
{
    // 检查缓冲区空间是否充足
    size_t frame_size = sizeof(JudgeFrameHeader) + 2 + data_size + 2;
    if (frame_size > tx_buffer.space())
        return false;

    // 帧头
    size_t size_prev = tx_buffer.available();
    JudgeFrameHeader header = {
        .SOF = 0xA5,
        .data_length = (uint16_t)data_size,
        .seq = tx_seq++
    };
    header.CRC8 =  myGet_CRC8_Check_Sum((uint8_t*)&header, 4, myCRC8_INIT);
    tx_buffer.add((uint8_t*)&header, sizeof(header));

    // 命令ID
    tx_buffer.add((uint8_t*)cmd_id, sizeof(cmd_id));

    // 数据
    tx_buffer.add(data, data_size);

    // 全帧CRC16校验
    uint16_t CRC16_calc = myGet_CRC16_Check_Sum((uint8_t*)(tx_buffer.data() + size_prev), frame_size - 2, myCRC16_INIT);
    tx_buffer.add((uint8_t*)&CRC16_calc, sizeof(CRC16_calc));

    return true;
}

void JudgeRoute::Tx_RegisterCallback(uint16_t cmd_id, JudgeTxCallback* callback)
{
    assert(tx_callback_count < JUDGE_TX_CALLBACK_MAX_N);
    for (int i = 0; i < tx_callback_count; i++)
        assert(cmd_id != tx_callbacks[i].first);

    tx_callbacks[tx_callback_count++] = {cmd_id, callback};
}

#pragma endregion

#pragma region Rx Logic

void JudgeRoute::Service_Rx()
{
    // 将接收到的数据存入缓冲区
    rx_receiver.Handle();
    if (rx_receiver.Available() > 0)
    {
        if (rx_buffer.space() < rx_receiver.Available())
            rx_buffer_overflow_flag = true;

        rx_buffer.add(rx_receiver.Data(), rx_receiver.Available());
        rx_receiver.ConsumeData();
    }

    // 解析缓冲区中的数据
    Rx_ProcessBuffer();
}

void JudgeRoute::Rx_ProcessBuffer()
{
    int incomplete_frame_start = -1;

    for (int i = 0; i < rx_buffer.available(); i++)
    {
        // 判断是否为普通帧头
        bool is_frame_header = rx_buffer[i] == 0xA5;

        // 判断是否为遥控帧头
        bool is_remote_frame_header;
        if (i == rx_buffer.available() - 1)
            is_remote_frame_header = rx_buffer[i] == 0xA9;
        else
            is_remote_frame_header = rx_buffer[i] == 0xA9 && rx_buffer[i + 1] == 0x53;

        // 调用对应的帧解析逻辑
        size_t max_size = rx_buffer.available() - i;
        int process_result;
        if (is_frame_header)
            process_result = Rx_ProcessFrame(&rx_buffer[i], max_size);
        else if (use_remote_frame && is_remote_frame_header)
            process_result = Rx_ProcessRemoteFrame(&rx_buffer[i], max_size);
        else
            continue;

        if (process_result > 0)  // 解析成功，process_result为帧长度
        {
            i += process_result - 1;
            incomplete_frame_start = -1;  // 若有完整帧出现在不完整帧之后，则不完整帧应当丢弃

            // 标记成功解析
            rx_frame_count++;
            rx_last_received_time = osKernelGetTickCount();
        }
        else if (process_result == FRAME_INCOMPLETE)  // 帧不完整
        {
            incomplete_frame_start = i;
        }
    }

    // 仅保留不完整帧
    if (incomplete_frame_start != -1)
        rx_buffer.consume(incomplete_frame_start);
    else
        rx_buffer.clear();
}

int JudgeRoute::Rx_ProcessFrame(const uint8_t* frame, size_t max_size)
{
    // 检查帧头完整性
    if (max_size < sizeof(JudgeFrameHeader))
        return FRAME_INCOMPLETE;

    // 校验帧头CRC8
    const auto* header = (JudgeFrameHeader*)frame;
    if (!myVerify_CRC8_Check_Sum((uint8_t*)frame, 5))
        return FRAME_BAD_FORMAT;

    // 检查帧完整性
    size_t frame_size = sizeof(JudgeFrameHeader) + 2 + header->data_length + 2;
    if (frame_size > max_size)
        return FRAME_INCOMPLETE;

    // 校验全帧CRC16
    if (!myVerify_CRC16_Check_Sum((uint8_t*)frame, frame_size))
        return FRAME_BAD_FORMAT;

    // 解析命令ID及数据，调用分发逻辑
    uint16_t cmd_id = *(uint16_t*)&frame[5];
    const uint8_t* data = &frame[7];
    Rx_DispatchData(cmd_id, data, header->data_length);

    return frame_size;
}

void JudgeRoute::Rx_RegisterCallback(uint16_t cmd_id, JudgeRxCallback* callback)
{
    assert(rx_callback_count < JUDGE_RX_CALLBACK_MAX_N);
    for (int i = 0; i < rx_callback_count; i++)
        assert(cmd_id != rx_callbacks[i].first);

    rx_callbacks[rx_callback_count++] = {cmd_id, callback};
}

void JudgeRoute::Rx_DispatchData(uint16_t cmd_id, const uint8_t* data, size_t data_size)
{
    // TODO log level
    elog_info("Judge", "%s received cmd_id=0x%04X size=%d", route_name, (int)cmd_id, (int)data_size);

    for (int i = 0; i < rx_callback_count; i++)
    {
        if (cmd_id == rx_callbacks[i].first)
        {
            (*rx_callbacks[i].second)(data, data_size);
            break;
        }
    }
}

static uint32_t ExtractBitsLittleEndian(const uint8_t *data, uint16_t bit_offset, uint8_t bit_length)
{
    uint32_t value = 0;
    for (uint8_t bit = 0; bit < bit_length; bit++)
    {
        uint16_t current_bit = bit_offset + bit;
        uint8_t bit_value = data[current_bit / 8] >> (current_bit % 8) & 0x01U;
        value |= (uint32_t)bit_value << bit;
    }
    return value;
}

int JudgeRoute::Rx_ProcessRemoteFrame(const uint8_t* frame, size_t max_size)
{
    if (max_size < 21)
        return FRAME_INCOMPLETE;

    if (!myVerify_CRC16_Check_Sum((uint8_t *)frame, 21))
        return FRAME_BAD_FORMAT;

    judge::TransmissionRemote remote_data;

    remote_data.channel_0 = (uint16_t)ExtractBitsLittleEndian(frame, 16, 11);
    remote_data.channel_1 = (uint16_t)ExtractBitsLittleEndian(frame, 27, 11);
    remote_data.channel_2 = (uint16_t)ExtractBitsLittleEndian(frame, 38, 11);
    remote_data.channel_3 = (uint16_t)ExtractBitsLittleEndian(frame, 49, 11);

    remote_data.mode_switch = (uint8_t)ExtractBitsLittleEndian(frame, 60, 2);
    remote_data.pause = (uint8_t)ExtractBitsLittleEndian(frame, 62, 1);
    remote_data.fn_1 = (uint8_t)ExtractBitsLittleEndian(frame, 63, 1);
    remote_data.fn_2 = (uint8_t)ExtractBitsLittleEndian(frame, 64, 1);
    remote_data.wheel = (uint16_t)ExtractBitsLittleEndian(frame, 65, 11);
    remote_data.trigger = (uint8_t)ExtractBitsLittleEndian(frame, 76, 1);

    remote_data.mouse_left = (uint8_t)ExtractBitsLittleEndian(frame, 128, 2);
    remote_data.mouse_right = (uint8_t)ExtractBitsLittleEndian(frame, 130, 2);
    remote_data.mouse_middle = (uint8_t)ExtractBitsLittleEndian(frame, 132, 2);

    remote_data.mouse_x = (int16_t)ExtractBitsLittleEndian(frame, 80, 16);
    remote_data.mouse_y = (int16_t)ExtractBitsLittleEndian(frame, 96, 16);
    remote_data.mouse_z = (int16_t)ExtractBitsLittleEndian(frame, 112, 16);

    remote_data.keyboard_value = (uint16_t)ExtractBitsLittleEndian(frame, 136, 16);

    remote_out.setExpiry(28);
    remote_out.write(remote_data);

    return 21;
}

bool JudgeRoute::Online() const
{
    return rx_frame_count > 0 && osKernelGetTickCount() - rx_last_received_time <= 1000;
}

#pragma endregion

#include "VisionNew.h"

#include "VisionProtocol.h"

constexpr int FRAME_INCOMPLETE = -1, FRAME_BAD_FORMAT = 0;

void VisionNew::Init()
{
    receiver.Init(VISION_NEW_RX_LENGTH, 1000);
    rx_buffer.init(VISION_NEW_RX_BUF_SIZE);

    sender.Init(VISION_NEW_TX_LENGTH, 0);
    tx_buffer.init(VISION_NEW_TX_BUF_SIZE);
}

void VisionNew::Service(uint32_t now_ms)
{
    receiver.Handle();
    if (size_t rx_len = receiver.Available())
    {
        rx_buffer.add(receiver.Data(), rx_len);
        receiver.ConsumeData();
    }
    Rx_ProcessBuffer();

    Tx_Collect();
    size_t send_length = std::min(tx_buffer.available(), !sender.HasData() ? VISION_NEW_TX_LENGTH : 0);
    if (send_length != 0)
    {
        sender.WriteData(tx_buffer.data(), send_length);
        tx_buffer.consume(send_length);
    }
    sender.Handle();
}

bool VisionNew::HealthCheck()
{
    if (!autoaim_cmd.Online())
        elog_warn("VisionNew", "Autoaim offline");

    return true;
}

void VisionNew::Rx_ProcessBuffer()
{
    int incomplete_frame_start = -1;
    for (int i = 0; i < rx_buffer.available(); i++)
    {
        bool is_header;
        if (i < rx_buffer.available() - 1)
            is_header = rx_buffer[i] == 0xAA && rx_buffer[i + 1] == 0x55;
        else
            is_header = rx_buffer[i] == 0xAA;

        if (!is_header)
            continue;

        int result = Rx_ProcessFrame(&rx_buffer[i], rx_buffer.available() - i);
        if (result > 0)
        {
            i += result - 1;
            incomplete_frame_start = -1;
        }
        else if (result == FRAME_INCOMPLETE)
        {
            incomplete_frame_start = i;
        }
    }

    if (incomplete_frame_start != -1)
        rx_buffer.consume(incomplete_frame_start);
    else
        rx_buffer.clear();
}

int VisionNew::Rx_ProcessFrame(const uint8_t* frame, size_t max_size)
{
    if (max_size < 6)
        return FRAME_INCOMPLETE;

    uint8_t cmd_id = frame[2], payload_length = frame[3];

    size_t expected_size = 6 + payload_length;
    if (expected_size > max_size)
        return FRAME_INCOMPLETE;

    uint16_t crc16_calc = Vision_CRC16_Modbus(&frame[3], payload_length + 1);
    uint16_t crc16_read = *(uint16_t*)&frame[expected_size - 2];
    if (crc16_calc != crc16_read)
    {
        elog_warn("VisionNew", "CRC error: calc=0x%04X, read=0x%04X", (int)crc16_calc, (int)crc16_read);
        return FRAME_BAD_FORMAT;
    }

    Rx_Dispatch(cmd_id, &frame[4], payload_length);
    elog_verbose("VisionNew", "Received cmd_id=%d, length=%d", (int)cmd_id, (int)payload_length);

    return expected_size;
}

void VisionNew::Rx_Dispatch(uint8_t cmd_id, const uint8_t* data, size_t data_length)
{
    Rx_DispatchTo(autoaim_cmd, cmd_id, data, data_length);
}

bool VisionNew::Tx_SendFrame(uint8_t cmd_id, const uint8_t* data, size_t data_length)
{
    size_t frame_size = 6 + data_length;
    if (frame_size > tx_buffer.space())
        return false;

    uint8_t header[] = {0xAA, 0x55, cmd_id, (uint8_t)data_length};
    tx_buffer.add(header, sizeof(header));
    tx_buffer.add(data, data_length);

    uint16_t crc16_calc = Vision_CRC16_Modbus(&tx_buffer[tx_buffer.available() - data_length - 1], data_length + 1);
    tx_buffer.add((uint8_t*)&crc16_calc, sizeof(crc16_calc));

    return true;
}

void VisionNew::Tx_Collect()
{
    Tx_CollectFrom(decision_feedback);
    Tx_CollectFrom(autoaim_feedback);
}

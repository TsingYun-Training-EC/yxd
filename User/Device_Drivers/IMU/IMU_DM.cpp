#include "IMU_DM.h"

#include <cassert>
#include <cstring>
#include "Plot.h"
#include "quaternion.h"

constexpr size_t IMU_DM_RX_LENGTH = 24;

constexpr int FRAME_INCOMPLETE = -1, FRAME_BAD_FORMAT = 0;

constexpr uint32_t WATCHDOG_TIMEOUT = 1000;

void IMU_DM::Init(const IMU_DM_Para& para)
{
    assert(para.use_acc_frame || para.use_angular_speed_frame || para.use_euler_angle_frame || para.use_quat_frame);

    this->para = para;

    rx_receiver.Init(para.uart_id, IMU_DM_RX_LENGTH, true, 1000);
    rx_buffer.init(IMU_DM_RX_LENGTH * 4);

    tx_sender.Init(para.uart_id, sizeof(IMU_DM_Frame), 0);

    imu_data_out.setExpiry(100);
}

void IMU_DM::Service(uint32_t now_ms)
{
    // 发送请求帧
    const bool* frame_flags = &para.use_acc_frame;
    do next_send_rid = (next_send_rid + 1) % 4; while (!frame_flags[next_send_rid]);
    SendRequestFrame(next_send_rid);
    tx_sender.Handle();

    // 接收到的数据转移至缓冲区
    rx_receiver.Handle();
    if (size_t rx_length = rx_receiver.Available())
    {
        rx_buffer.add(rx_receiver.Data(), rx_length);
        rx_receiver.ConsumeData();
    }

    // 解析缓冲区中的数据
    Service_ProcessBuffer();

    // 写入输出
    if (Online())
    {
        imu_data_out.write(data);

        Plot_Set("IMU_DM", {data.yaw, data.pitch, data.roll});
    }
}

bool IMU_DM::HealthCheck()
{
    if (!Online())
    {
        if (rx_receiver.Online())
        {
            bool any_frame_received = false;
            for (int i = 0; i < 4; i++)
                any_frame_received |= last_received_time[i] != UINT32_MAX && HAL_GetTick() - last_received_time[i] <= WATCHDOG_TIMEOUT;

            if (any_frame_received)
                elog_warn("IMU_DM", "IMU UART%d id=%d offline: frame integrity error", (int)para.uart_id, (int)para.device_addr);
            else
                elog_warn("IMU_DM", "IMU UART%d id=%d offline: data format error", (int)para.uart_id, (int)para.device_addr);
        }
        else
        {
            elog_warn("IMU_DM", "IMU UART%d id=%d offline: UART no Rx", (int)para.uart_id, (int)para.device_addr);
        }

        return false;
    }

    return true;
}

TaskPara IMU_DM::GetTaskPara()
{
    return {
        .period_ms = 1,
        .stack_words = 512,
        .priority = kPriorityHardRealtime
    };
}

bool IMU_DM::Online() const
{
    uint32_t current_time = HAL_GetTick();
    const bool* frame_flags = &para.use_acc_frame;
    for (int i = 0; i < 4; i++)
    {
        if (frame_flags[i] && (last_received_time[i] == UINT32_MAX || current_time - last_received_time[i] > WATCHDOG_TIMEOUT))
            return false;
    }
    return true;
}

void IMU_DM::Service_ProcessBuffer()
{
    int incomplete_start = -1;
    for (int i = 0; i < rx_buffer.available(); i++)
    {
        bool is_frame_header = rx_buffer[i] == 0xA5;

        if (is_frame_header)
        {
            int process_result = ProcessFrame(rx_buffer.data(), rx_buffer.available() - i);
            if (process_result > 0)
            {
                i += process_result - 1;
                incomplete_start = -1;
            }
            else if (process_result == FRAME_INCOMPLETE)
            {
                incomplete_start = i;
            }
        }
    }

    if (incomplete_start != -1)
        rx_buffer.consume(incomplete_start);
    else
        rx_buffer.clear();
}

int IMU_DM::ProcessFrame(const uint8_t* frame_data, size_t max_size)
{
    // 确认数据长度充足
    if (max_size < sizeof(IMU_DM_Frame))
        return FRAME_INCOMPLETE;
    const auto* frame = (IMU_DM_Frame*)frame_data;

    // 检查帧格式正确性
    bool header_tail_ok = frame->frame_header == 0xA5 && frame->frame_tail == 0x5A;
    bool status_ok = frame->status == 0;
    if (!(header_tail_ok && status_ok))
        return FRAME_BAD_FORMAT;

    // 过滤设备地址
    bool addr_correct = frame->device_addr == para.device_addr;
    if (!addr_correct)
        return sizeof(IMU_DM_Frame);

    // 解析数据
    constexpr float RAD_TO_DEG = 180.0f / PI;
    constexpr float STANDARD_GRAVITY = 9.80665f;

    switch (frame->rid)
    {
        case 0:
            data.acc_X = frame->payload[0] / STANDARD_GRAVITY;
            data.acc_Y = frame->payload[1] / STANDARD_GRAVITY;
            data.acc_Z = frame->payload[2] / STANDARD_GRAVITY;
            break;

        case 1:
            data.gyr_X = frame->payload[0] * RAD_TO_DEG;
            data.gyr_Y = frame->payload[1] * RAD_TO_DEG;
            data.gyr_Z = frame->payload[2] * RAD_TO_DEG;
            break;

        case 2:
            {
                const Quaternion attitude = DM_EulerZYX_ToQuaternion(frame->payload[0], frame->payload[1], frame->payload[2]);
                const Vectorf<3> euler_rad = attitude.toEulerAngles();

                data.roll = euler_rad[0][0] * RAD_TO_DEG;
                data.pitch = euler_rad[1][0] * RAD_TO_DEG;
                data.yaw = euler_rad[2][0] * RAD_TO_DEG;
            }
            break;

        case 3:
            data.quat_W = frame->payload[0];
            data.quat_X = frame->payload[1];
            data.quat_Y = frame->payload[2];
            data.quat_Z = frame->payload[3];
            break;

        default:
            return FRAME_BAD_FORMAT;
    }

    last_received_time[frame->rid] = HAL_GetTick();

    elog_verbose("IMU_DM", "Received frame device_id=0x%X, rid=%d", (int)frame->device_addr, (int)frame->rid);

    return sizeof(IMU_DM_Frame);
}

void IMU_DM::SendRequestFrame(uint8_t rid)
{
    IMU_DM_Frame request_frame = {.device_addr = (uint8_t)para.device_addr, .rid = rid};

    if (!tx_sender.HasData())
        tx_sender.WriteData((uint8_t*)&request_frame, sizeof(request_frame));
}

Quaternion IMU_DM::DM_EulerZYX_ToQuaternion(float roll, float pitch, float yaw)
{
    constexpr float DEG_TO_RAD = PI / 180.0f;

    const Quaternion q_roll = Quaternion::FromAngleAxis(roll * DEG_TO_RAD, Vectorf<3>{1.0f, 0.0f, 0.0f});
    const Quaternion q_pitch = Quaternion::FromAngleAxis(pitch * DEG_TO_RAD, Vectorf<3>{0.0f, 1.0f, 0.0f});
    const Quaternion q_yaw = Quaternion::FromAngleAxis(yaw * DEG_TO_RAD, Vectorf<3>{0.0f, 0.0f, 1.0f});

    return q_yaw * q_pitch * q_roll;
}

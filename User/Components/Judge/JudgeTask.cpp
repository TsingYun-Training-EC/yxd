/**
  ******************************************************************************
  * @FileName            JudgeTask.cpp
  * @Description         裁判系统通信模块（RTOS适配版）
  * @author              Sheng Shangyun & Zang Chenrui
  * @note
  *                      基于老框架迁移：
  *                      1. 保留 Receiver / Sender / DataRouter 结构
  *                      2. 保留协议解析与数据路由表
  *                      3. 将 watchdog 从循环计数改成时间戳
  *                      4. 将 Handle/Reset 风格扩展为 Init/Service 风格
  ******************************************************************************
  */

#include "JudgeTask.h"

#include "JudgeOfficial.h"
#include "board_params.h"
#include "feature_config.h"
#include "monitor_params.h"

#include <string.h>
#include <algorithm>

#include "core_cm7.h"

/* ========================= 工具函数 ========================= */

static uint32_t ExtractBitsLittleEndian(const uint8_t *data,
                                        uint16_t bit_offset,
                                        uint8_t bit_length)
{
    uint32_t value = 0U;
    for (uint8_t bit = 0U; bit < bit_length; bit++)
    {
        uint16_t current_bit = bit_offset + bit;
        uint8_t bit_value = (data[current_bit / 8U] >> (current_bit % 8U)) & 0x01U;
        value |= ((uint32_t)bit_value << bit);
    }
    return value;
}

/* ========================= UART接收辅助 ========================= */

size_t UART_Get_ReceivedLength(UART_HandleTypeDef *huart)
{
    DMA_Stream_TypeDef *instance = (DMA_Stream_TypeDef *)huart->hdmarx->Instance;
    return huart->RxXferSize - instance->NDTR;
}

/* ========================= JudgeUartReceiver ========================= */

void JudgeUartReceiver::Init(UART_HandleTypeDef *huart,
                             JudgeFrameReceivedCallback_t callback,
                             bool enable_transmission_remote_protocol)
{
    HUart = huart;
    FrameReceivedCallback = callback;
    EnableTransmissionRemoteProtocol = enable_transmission_remote_protocol;

    buffer_count = 0U;
    Online = false;

    last_rx_tick = HAL_GetTick();
    last_reset_tick = 0U;

    memset(rx_data, 0, sizeof(rx_data));
    memset(buffer, 0, sizeof(buffer));
}

void JudgeUartReceiver::StartReceive()
{
    Reset();
}

void JudgeUartReceiver::Reset()
{
    buffer_count = 0U;
    Online = false;

    last_rx_tick = HAL_GetTick();
    last_reset_tick = last_rx_tick;

    if (HUart == nullptr)
    {
        return;
    }

    HAL_UART_AbortReceive(HUart);
    SCB_CleanDCache_by_Addr((uint32_t *)rx_data, JUDGE_RX_RECV_LEN);

    if (HAL_UART_Receive_DMA(HUart, rx_data, JUDGE_RX_RECV_LEN) != HAL_OK)
    {
        Error_Handler();
    }
}

void JudgeUartReceiver::Service(uint32_t now_ms)
{
    Process_Buffer();

    if ((now_ms - last_rx_tick) > JUDGE_WATCHDOG_TIMEOUT_MS)
    {
        Online = false;

        if ((now_ms - last_reset_tick) > JUDGE_WATCHDOG_TIMEOUT_MS)
        {
            Reset();
        }
    }
}

void JudgeUartReceiver::Handle()
{
    Service(HAL_GetTick());
}

void JudgeUartReceiver::UartRxCpltCallback()
{
    if (HUart == nullptr)
    {
        return;
    }

    size_t recv_len = UART_Get_ReceivedLength(HUart);
    if (recv_len == 0U)
    {
        if (HAL_UART_Receive_DMA(HUart, rx_data, JUDGE_RX_RECV_LEN) != HAL_OK)
        {
            Error_Handler();
        }
        return;
    }

    if (buffer_count + recv_len > JUDGE_RX_BUFFER_LEN)
    {
        buffer_count = 0U;
    }

    SCB_InvalidateDCache_by_Addr((uint32_t *)rx_data, JUDGE_RX_RECV_LEN);
    memcpy(buffer + buffer_count, rx_data, recv_len);
    SCB_CleanDCache_by_Addr((uint32_t *)rx_data, JUDGE_RX_RECV_LEN);

    buffer_count += recv_len;
    last_rx_tick = HAL_GetTick();

    if (HAL_UART_Receive_DMA(HUart, rx_data, JUDGE_RX_RECV_LEN) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ========================= 数据帧解析 ========================= */

void JudgeUartReceiver::Process_Buffer()
{
    size_t remaining_start = 0U;

    for (size_t read_pos = 0U; read_pos < buffer_count; read_pos++)
    {
        if (buffer[read_pos] == JUDGE_FRAME_SOF)
        {
            size_t frame_length = Process_Frame(buffer + read_pos,
                                                buffer_count - read_pos);

            if (frame_length != 0U)
            {
                read_pos += frame_length - 1U;
                remaining_start = read_pos + 1U;

                last_rx_tick = HAL_GetTick();
                Online = true;
                continue;
            }
        }

        if (EnableTransmissionRemoteProtocol &&
            buffer[read_pos] == TRANSMISSION_REMOTE_SOF_1 &&
            (read_pos + 1U) < buffer_count &&
            buffer[read_pos + 1U] == TRANSMISSION_REMOTE_SOF_2)
        {
            size_t frame_length = Process_TransmissionRemoteFrame(buffer + read_pos,
                                                                  buffer_count - read_pos);

            if (frame_length != 0U)
            {
                read_pos += frame_length - 1U;
                remaining_start = read_pos + 1U;

                last_rx_tick = HAL_GetTick();
                Online = true;
                continue;
            }
        }
    }

    if (remaining_start < buffer_count)
    {
        size_t remaining_count = buffer_count - remaining_start;
        if (remaining_start > 0U)
        {
            memmove(buffer, buffer + remaining_start, remaining_count);
        }
        buffer_count = remaining_count;
    }
    else
    {
        buffer_count = 0U;
    }
}

size_t JudgeUartReceiver::Process_Frame(const uint8_t *content, size_t available_size)
{
    /* frame_header(5) + cmd_id(2) + crc16(2) => 最短 9 字节 */
    if (available_size < 9U)
    {
        return 0U;
    }

    if (content[0] != JUDGE_FRAME_SOF)
    {
        return 0U;
    }

    if (!myVerify_CRC8_Check_Sum((uint8_t *)content, 5U))
    {
        return 0U;
    }

    uint16_t header_data_length = MAKE_UINT16(content[1], content[2]);
    size_t frame_total_length = 9U + header_data_length;

    if (available_size < frame_total_length)
    {
        return 0U;
    }

    if (!myVerify_CRC16_Check_Sum((uint8_t *)content, frame_total_length))
    {
        return 0U;
    }

    uint16_t command_id = MAKE_UINT16(content[5], content[6]);
    const uint8_t *data_begin = content + 7U;

    if (FrameReceivedCallback != nullptr)
    {
        FrameReceivedCallback(command_id, data_begin, header_data_length);
    }

    return frame_total_length;
}

size_t JudgeUartReceiver::Process_TransmissionRemoteFrame(const uint8_t *content,
                                                          size_t available_size)
{
    if (available_size < TRANSMISSION_REMOTE_FRAME_LEN)
    {
        return 0U;
    }

    if (content[0] != TRANSMISSION_REMOTE_SOF_1 ||
        content[1] != TRANSMISSION_REMOTE_SOF_2)
    {
        return 0U;
    }

    if (!myVerify_CRC16_Check_Sum((uint8_t *)content, TRANSMISSION_REMOTE_FRAME_LEN))
    {
        return 0U;
    }

    if (FrameReceivedCallback != nullptr)
    {
        FrameReceivedCallback(TRANSMISSION_REMOTE_CMD_ID,
                              content,
                              TRANSMISSION_REMOTE_FRAME_LEN);
    }

    return TRANSMISSION_REMOTE_FRAME_LEN;
}

/* ========================= JudgeDataTypeInfo ========================= */

JudgeDataTypeInfo::JudgeDataTypeInfo(uint16_t command_id_,
                                     void *copy_target_,
                                     size_t copy_expected_size_,
                                     JudgeReceiveCallback_t callback_)
    : command_id(command_id_),
      copy_target(copy_target_),
      copy_expected_size(copy_expected_size_),
      callback(callback_)
{
}

JudgeDataTypeInfo JudgeDataTypeInfo::LIST_END = {0, nullptr, 0, nullptr};

/* ========================= Judge主类数据分发 ========================= */

void Judge::Process_Data(uint16_t command_id,
                         const uint8_t *data,
                         size_t size,
                         const JudgeDataTypeInfo *data_type_list)
{
    for (uint32_t index = 0U;
         data_type_list[index].command_id != JudgeDataTypeInfo::LIST_END.command_id;
         index++)
    {
        const auto &info = data_type_list[index];
        if (info.command_id == command_id)
        {
            Process_DataWithType(info, data, size);
            break;
        }
    }
}

void Judge::Process_DataWithType(const JudgeDataTypeInfo &info,
                                 const uint8_t *data,
                                 size_t size)
{
    if (info.copy_target != nullptr && size == info.copy_expected_size)
    {
        memcpy(info.copy_target, data, size);
    }

    if (info.callback != nullptr)
    {
        info.callback(data, size);
    }
}

/* ========================= JudgeUartSender ========================= */

bool UART_TransmitReady(UART_HandleTypeDef *huart)
{
    return huart->gState == HAL_UART_STATE_READY;
}

void JudgeUartSender::Init(UART_HandleTypeDef *huart)
{
    HUart = huart;
    Reset();
}

void JudgeUartSender::Send(uint16_t command_id,
                           const uint8_t *data,
                           size_t data_length)
{
    size_t frame_length = ConstructFrame(buffer + buffer_count,
                                         JUDGE_TX_BUFFER_LEN - buffer_count,
                                         command_id,
                                         data,
                                         data_length);

    if (frame_length == 0U)
    {
        return;
    }

    buffer_count += frame_length;
}

void JudgeUartSender::Service()
{
    if (buffer_count == 0U)
    {
        return;
    }

    if (!UART_TransmitReady(HUart))
    {
        return;
    }

    size_t send_count = std::min(buffer_count, JUDGE_TX_SEND_LIMIT);
    memcpy(tx_data, buffer, send_count);
    memmove(buffer, buffer + send_count, buffer_count - send_count);

    SCB_CleanDCache_by_Addr((uint32_t *)tx_data, JUDGE_TX_SEND_LIMIT);

    if (HAL_UART_Transmit_DMA(HUart, tx_data, send_count) == HAL_OK)
    {
        buffer_count -= send_count;
    }
    else
    {
        Error_Handler();
    }

    SCB_InvalidateDCache_by_Addr((uint32_t *)tx_data, JUDGE_TX_SEND_LIMIT);
}

void JudgeUartSender::Handle()
{
    Service();
}

size_t JudgeUartSender::ConstructFrame(uint8_t *buf,
                                       size_t available_length,
                                       uint16_t command_id,
                                       const uint8_t *data,
                                       size_t data_length)
{
    size_t frame_length = data_length + 9U;
    if (frame_length > available_length)
    {
        return 0U;
    }

    static uint8_t seq = 0U;

    buf[0] = JUDGE_FRAME_SOF;
    buf[1] = LOW_BYTE(data_length);
    buf[2] = HIGH_BYTE(data_length);
    buf[3] = seq++;

    uint8_t header_crc8 = myGet_CRC8_Check_Sum(buf, 4U, myCRC8_INIT);
    buf[4] = header_crc8;

    buf[5] = LOW_BYTE(command_id);
    buf[6] = HIGH_BYTE(command_id);

    if ((data != nullptr) && (data_length > 0U))
    {
        memcpy(buf + 7U, data, data_length);
    }

    size_t tail_start = data_length + 7U;
    uint16_t frame_crc16 = myGet_CRC16_Check_Sum(buf, frame_length - 2U, myCRC16_INIT);
    buf[tail_start] = LOW_BYTE(frame_crc16);
    buf[tail_start + 1U] = HIGH_BYTE(frame_crc16);

    return frame_length;
}

void JudgeUartSender::Reset()
{
    buffer_count = 0U;
    memset(tx_data, 0, sizeof(tx_data));
    memset(buffer, 0, sizeof(buffer));
}

/* ========================= Judge ========================= */

Judge Judge::judge;

void Judge::Init()
{
    memset(&Data, 0, sizeof(Data));
}

void Judge::InitNormal(UART_HandleTypeDef *huart)
{
#ifdef ENABLE_JUDGE_NORMAL
    normal_receiver.Init(huart, Judge::Normal_FrameReceivedCallback, false);
    normal_receiver.StartReceive();

    normal_sender.Init(huart);
#else
    (void)huart;
#endif
}

void Judge::InitTransmission(UART_HandleTypeDef *huart)
{
#ifdef ENABLE_JUDGE_TRANSMISSION
    transmission_receiver.Init(huart,
                               Judge::Transmission_FrameReceivedCallback,
                               true);
    transmission_receiver.StartReceive();

    transmission_sender.Init(huart);
#else
    (void)huart;
#endif
}

void Judge::Reset()
{
    Init();

#ifdef ENABLE_JUDGE_NORMAL
    InitNormal(&JUDGE_UART);
#endif

#ifdef ENABLE_JUDGE_TRANSMISSION
    InitTransmission(&TRANSMISSION_UART);
#endif
}

void Judge::Service(uint32_t now_ms)
{
#ifdef ENABLE_JUDGE_NORMAL
    normal_receiver.Service(now_ms);
    normal_sender.Service();
#endif

#ifdef ENABLE_JUDGE_TRANSMISSION
    transmission_receiver.Service(now_ms);
    transmission_sender.Service();
#endif
}

void Judge::Handle()
{
    Service(HAL_GetTick());
}

void Judge::Normal_FrameReceivedCallback(uint16_t command_id,
                                         const uint8_t *data,
                                         size_t size)
{
    Judge::judge.Process_Data(command_id, data, size, Get_Judge_Normal_DataTypes());
}

void Judge::Transmission_FrameReceivedCallback(uint16_t command_id,
                                               const uint8_t *data,
                                               size_t size)
{
    Judge::judge.Process_Data(command_id, data, size, Get_Judge_Transmission_DataTypes());
}

void Judge::NormalUartRxCpltCallback()
{
#ifdef ENABLE_JUDGE_NORMAL
    normal_receiver.UartRxCpltCallback();
#endif
}

void Judge::TransmissionUartRxCpltCallback()
{
#ifdef ENABLE_JUDGE_TRANSMISSION
    transmission_receiver.UartRxCpltCallback();
#endif
}

void Judge::Normal_UartRxCpltCallback()
{
    NormalUartRxCpltCallback();
}

void Judge::Transmission_UartRxCpltCallback()
{
    TransmissionUartRxCpltCallback();
}

bool Judge::NormalOnline() const
{
#ifdef ENABLE_JUDGE_NORMAL
    return normal_receiver.Online;
#else
    return false;
#endif
}

bool Judge::TransmissionOnline() const
{
#ifdef ENABLE_JUDGE_TRANSMISSION
    return transmission_receiver.Online;
#else
    return false;
#endif
}

bool Judge::Online() const
{
#if defined(ENABLE_JUDGE_NORMAL) && defined(ENABLE_JUDGE_TRANSMISSION)
    return NormalOnline() || TransmissionOnline();
#elif defined(ENABLE_JUDGE_NORMAL)
    return NormalOnline();
#elif defined(ENABLE_JUDGE_TRANSMISSION)
    return TransmissionOnline();
#else
    return false;
#endif
}

bool Judge::Normal_Online() const
{
    return NormalOnline();
}

bool Judge::Transmission_Online() const
{
    return TransmissionOnline();
}

void Judge::Normal_Send(uint16_t command_id, const uint8_t *data, size_t data_length)
{
#ifdef ENABLE_JUDGE_NORMAL
    normal_sender.Send(command_id, data, data_length);
#else
    (void)command_id;
    (void)data;
    (void)data_length;
#endif
}

void Judge::Transmission_Send(uint16_t command_id, const uint8_t *data, size_t data_length)
{
#ifdef ENABLE_JUDGE_TRANSMISSION
    transmission_sender.Send(command_id, data, data_length);
#else
    (void)command_id;
    (void)data;
    (void)data_length;
#endif
}

/* ========================= 键鼠接口 ========================= */

int16_t KeyMouse_GetMouseXSpeed()
{
    return Judge::judge.Data.RemoteControl.mouse_x;
}

int16_t KeyMouse_GetMouseYSpeed()
{
    return Judge::judge.Data.RemoteControl.mouse_y;
}

int16_t KeyMouse_GetMouseWheelSpeed()
{
    return Judge::judge.Data.RemoteControl.mouse_z;
}

bool KeyMouse_GetMouseLeft()
{
    return (bool)Judge::judge.Data.RemoteControl.left_button_down;
}

bool KeyMouse_GetMouseRight()
{
    return (bool)Judge::judge.Data.RemoteControl.right_button_down;
}

bool KeyMouse_GetKey(Key_t key)
{
    uint16_t keyboard_value = Judge::judge.Data.RemoteControl.keyboard_value;
    return (keyboard_value & key) == key;
}

/* ========================= 特殊数据解析 ========================= */

void Judge_Process_CustomRobotData(const uint8_t *data, size_t size)
{
    if (size > sizeof(ext_custom_robot_data_t::data))
    {
        return;
    }

    if (size > 0U)
    {
        memcpy(Judge::judge.Data.CustomRobotData.data, data, size);
    }

    Judge::judge.Data.CustomRobotData.data_size = size;
}

void Judge_Process_TransmissionRemoteData(const uint8_t *data, size_t size)
{
    if (size != TRANSMISSION_REMOTE_FRAME_LEN)
    {
        return;
    }

    if (data[0] != TRANSMISSION_REMOTE_SOF_1 || data[1] != TRANSMISSION_REMOTE_SOF_2)
    {
        return;
    }

    if (!myVerify_CRC16_Check_Sum((uint8_t *)data, TRANSMISSION_REMOTE_FRAME_LEN))
    {
        return;
    }

    auto &remote_data = Judge::judge.Data.TransmissionRemoteData;
    remote_data.channel_0 = (uint16_t)ExtractBitsLittleEndian(data, 16, 11);
    remote_data.channel_1 = (uint16_t)ExtractBitsLittleEndian(data, 27, 11);
    remote_data.channel_2 = (uint16_t)ExtractBitsLittleEndian(data, 38, 11);
    remote_data.channel_3 = (uint16_t)ExtractBitsLittleEndian(data, 49, 11);
    remote_data.mode_switch = (uint8_t)ExtractBitsLittleEndian(data, 60, 2);
    remote_data.pause = (uint8_t)ExtractBitsLittleEndian(data, 62, 1);
    remote_data.fn_1 = (uint8_t)ExtractBitsLittleEndian(data, 63, 1);
    remote_data.fn_2 = (uint8_t)ExtractBitsLittleEndian(data, 64, 1);
    remote_data.wheel = (uint16_t)ExtractBitsLittleEndian(data, 65, 11);
    remote_data.trigger = (uint8_t)ExtractBitsLittleEndian(data, 76, 1);

    auto &keymouse_data = Judge::judge.Data.RemoteControl;
    keymouse_data.mouse_x = (int16_t)ExtractBitsLittleEndian(data, 80, 16);
    keymouse_data.mouse_y = (int16_t)ExtractBitsLittleEndian(data, 96, 16);
    keymouse_data.mouse_z = (int16_t)ExtractBitsLittleEndian(data, 112, 16);

    uint8_t mouse_left = (uint8_t)ExtractBitsLittleEndian(data, 128, 2);
    uint8_t mouse_right = (uint8_t)ExtractBitsLittleEndian(data, 130, 2);
    uint8_t mouse_middle = (uint8_t)ExtractBitsLittleEndian(data, 132, 2);

    remote_data.mouse_left = mouse_left;
    remote_data.mouse_right = mouse_right;
    remote_data.mouse_middle = mouse_middle;

    keymouse_data.left_button_down = (int8_t)(mouse_left != 0U);
    keymouse_data.right_button_down = (int8_t)(mouse_right != 0U);
    keymouse_data.keyboard_value = (uint16_t)ExtractBitsLittleEndian(data, 136, 16);
    keymouse_data.reserved = 0;
}

/* ========================= 数据路由表 ========================= */

#define COPY_TO(TARGET) (&(TARGET)), (sizeof(decltype(TARGET)))

JudgeDataTypeInfo *Get_Judge_Normal_DataTypes()
{
    static JudgeDataTypeInfo Judge_Normal_DataTypes[] = {
        /* 10Hz */
        {0x0201, COPY_TO(Judge::judge.Data.RobotStatus), nullptr},
        {0x0202, COPY_TO(Judge::judge.Data.PowerHeat), nullptr},
        {0x0208, COPY_TO(Judge::judge.Data.BulletRemaining), nullptr},

        /* 3Hz */
        {0x0003, COPY_TO(Judge::judge.Data.RobotHP), nullptr},
        {0x0104, COPY_TO(Judge::judge.Data.RefereeWarning), nullptr},
        {0x0204, COPY_TO(Judge::judge.Data.Buff), nullptr},
        {0x0209, COPY_TO(Judge::judge.Data.RfidStatus), nullptr},
        {0x020A, COPY_TO(Judge::judge.Data.DartClientCmd), nullptr},

        /* 1Hz */
        {0x0001, COPY_TO(Judge::judge.Data.GameStatus), nullptr},
        {0x0203, COPY_TO(Judge::judge.Data.RobotPos), nullptr},
        {0x0206, COPY_TO(Judge::judge.Data.RobotHurt), nullptr},
        {0x0207, COPY_TO(Judge::judge.Data.ShootData), nullptr},
        {0x020B, COPY_TO(Judge::judge.Data.GroundRobotPos), nullptr},
        {0x020C, COPY_TO(Judge::judge.Data.RadarMarkData), nullptr},
        {0x020D, COPY_TO(Judge::judge.Data.SentryInfo), nullptr},
        {0x020E, COPY_TO(Judge::judge.Data.RadarInfo), nullptr},
        {0x0303, COPY_TO(Judge::judge.Data.MapCommand), nullptr},

        /* 稀有帧 */
        {0x0002, COPY_TO(Judge::judge.Data.GameResult), nullptr},
        {0x0101, COPY_TO(Judge::judge.Data.EventData), nullptr},
        {0x0105, COPY_TO(Judge::judge.Data.DartData), nullptr},

        JudgeDataTypeInfo::LIST_END
    };

    return Judge_Normal_DataTypes;
}

JudgeDataTypeInfo *Get_Judge_Transmission_DataTypes()
{
    static JudgeDataTypeInfo Judge_Transmission_DataTypes[] = {
        /* 30Hz */
        {0x0304, COPY_TO(Judge::judge.Data.RemoteControl), nullptr},
        {TRANSMISSION_REMOTE_CMD_ID, nullptr, 0, Judge_Process_TransmissionRemoteData},
        {0x0302, nullptr, 0, Judge_Process_CustomRobotData},

        /* 低频结果帧 */
        {0x0F01, COPY_TO(Judge::judge.Data.SetTransmissionChannel_Result), nullptr},
        {0x0F02, COPY_TO(Judge::judge.Data.GetTransmissionChannel_Result), nullptr},

        JudgeDataTypeInfo::LIST_END
    };

    return Judge_Transmission_DataTypes;
}

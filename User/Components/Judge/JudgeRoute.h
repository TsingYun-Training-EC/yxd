#ifndef JUDGE_ROUTE_H
#define JUDGE_ROUTE_H

#include "Judge_Data.h"
#include "Judge_Config.h"
#include "UartSender.h"
#include "UartReceiver.h"
#include "Buffer.h"
#include "Messaging.h"

using JudgeRxCallback = void(const uint8_t* data, size_t data_size);

using JudgeTxCallback = std::pair<size_t, const uint8_t*>();

/**
 * @brief 裁判系统链路
 * @details 负责一个裁判系统链路的通信收发
 */
class JudgeRoute
{
public:
    uint32_t uart_id;
    bool use_remote_frame = false;
    const char* route_name = "";

    Output<judge::TransmissionRemote> remote_out{};

private:
    UartSender tx_sender;
    Buffer tx_buffer{};
    uint8_t tx_seq = 0;
    std::pair<uint16_t, JudgeTxCallback*> tx_callbacks[JUDGE_TX_CALLBACK_MAX_N]{};
    size_t tx_callback_count = 0;
    bool tx_buffer_overflow_flag = false;

    UartReceiver rx_receiver;
    Buffer rx_buffer{};
    std::pair<uint16_t, JudgeRxCallback*> rx_callbacks[JUDGE_RX_CALLBACK_MAX_N]{};
    size_t rx_callback_count = 0;
    bool rx_buffer_overflow_flag = false;
    size_t rx_frame_count = 0;
    uint32_t rx_last_received_time = 0;

public:
    void Init();

    void Service(uint32_t now_ms);

    bool HealthCheck();

    void Rx_RegisterCallback(uint16_t cmd_id, JudgeRxCallback* callback);

    void Tx_RegisterCallback(uint16_t cmd_id, JudgeTxCallback* callback);

    bool Online() const;

private:
    void Service_Tx();
    bool Tx_ConstructFrame(uint16_t cmd_id, const uint8_t* data, size_t data_size);

    void Service_Rx();
    void Rx_ProcessBuffer();
    int Rx_ProcessFrame(const uint8_t* frame, size_t max_size);
    void Rx_DispatchData(uint16_t cmd_id, const uint8_t* data, size_t data_size);
    int Rx_ProcessRemoteFrame(const uint8_t* frame, size_t max_size);

    static constexpr int FRAME_BAD_FORMAT = 0;
    static constexpr int FRAME_INCOMPLETE = -1;
};

#endif  // JUDGE_ROUTE_H

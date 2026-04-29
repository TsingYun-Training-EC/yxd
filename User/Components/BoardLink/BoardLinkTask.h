#ifndef BOARD_LINK_TASK_H
#define BOARD_LINK_TASK_H

#include "CANTask.h"
#include "board_link_params.h"

#include <stdint.h>

typedef uint8_t (*BoardLinkPackFn)(void* user, uint8_t data[8]);
typedef void (*BoardLinkUnpackFn)(void* user, const uint8_t* data, uint8_t len);

typedef struct
{
    uint32_t id;
    uint16_t period_ms;
    uint32_t last_tx_ms;
    void* user;
    BoardLinkPackFn pack;
    uint8_t enable;
} BoardLinkTxItem_t;

typedef struct
{
    uint32_t id;
    uint16_t timeout_ms;
    uint32_t last_rx_ms;
    uint8_t online;
    uint8_t enable;
    void* user;
    BoardLinkUnpackFn unpack;
    CAN_Device_t can;
} BoardLinkRxItem_t;

class BoardLink_GimbalToChassis
{
public:
    static BoardLink_GimbalToChassis link;
    BoardLink_GimbalToChassis();
    void Init(CanType_e bus);
    void Service(uint32_t now_ms);

    uint8_t RegisterTx(uint32_t id, uint16_t period_ms, BoardLinkPackFn pack, void* user);

    uint8_t RegisterRx(uint32_t id, uint16_t timeout_ms, BoardLinkUnpackFn unpack, void* user);

    uint8_t IsRxOnline(uint32_t id) const;
    uint8_t IsAnyRxOnline() const;
    void Clear();

private:
    static void RxCallback(void* device, const CAN_Frame_t* frame);
    static void OfflineCallback(void* device);

private:
    CanType_e bus_;
    BoardLinkTxItem_t tx_items_[BOARDLINK_MAX_TX_ITEMS];
    BoardLinkRxItem_t rx_items_[BOARDLINK_MAX_RX_ITEMS];
    uint8_t tx_count_;
    uint8_t rx_count_;
    uint8_t initialized_;
};

class BoardLink_ChassisToGimbal
{
public:
    static BoardLink_ChassisToGimbal link;

    BoardLink_ChassisToGimbal();

    void Init(CanType_e bus);
    void Service(uint32_t now_ms);

    uint8_t RegisterTx(uint32_t id, uint16_t period_ms, BoardLinkPackFn pack, void* user);

    uint8_t RegisterRx(uint32_t id, uint16_t timeout_ms, BoardLinkUnpackFn unpack, void* user);

    uint8_t IsRxOnline(uint32_t id) const;
    uint8_t IsAnyRxOnline() const;
    void Clear();

private:
    static void RxCallback(void* device, const CAN_Frame_t* frame);
    static void OfflineCallback(void* device);

private:
    CanType_e bus_;
    BoardLinkTxItem_t tx_items_[BOARDLINK_MAX_TX_ITEMS];
    BoardLinkRxItem_t rx_items_[BOARDLINK_MAX_RX_ITEMS];
    uint8_t tx_count_;
    uint8_t rx_count_;
    uint8_t initialized_;
};

/* 小端序打包工具，业务 pack/unpack 可以直接用 */
void BoardLink_PutU16(uint8_t* data, uint8_t index, uint16_t value);
void BoardLink_PutI16(uint8_t* data, uint8_t index, int16_t value);
void BoardLink_PutU32(uint8_t* data, uint8_t index, uint32_t value);

uint16_t BoardLink_GetU16(const uint8_t* data, uint8_t index);
int16_t BoardLink_GetI16(const uint8_t* data, uint8_t index);
uint32_t BoardLink_GetU32(const uint8_t* data, uint8_t index);
#endif /* BOARD_LINK_TASK_H */
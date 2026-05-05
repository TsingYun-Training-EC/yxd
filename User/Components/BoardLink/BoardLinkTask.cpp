#include "BoardLinkTask.h"
#include "board_params.h"
#include <string.h>

BoardLink_GimbalToChassis BoardLink_GimbalToChassis::link;
BoardLink_ChassisToGimbal BoardLink_ChassisToGimbal::link;
namespace
{
    static uint8_t BoardLink_IsValidLen(uint8_t len)
    {
        return (len <= 8U) ? 1U : 0U;
    }

    void BoardLink_PutU16(uint8_t* data, uint8_t index, uint16_t value)
    {
        if ((data == nullptr) || (index > 6U))
        {
            return;
        }

        data[index] = static_cast<uint8_t>(value);
        data[index + 1U] = static_cast<uint8_t>(value >> 8);
    }

    void BoardLink_PutI16(uint8_t* data, uint8_t index, int16_t value)
    {
        BoardLink_PutU16(data, index, static_cast<uint16_t>(value));
    }

    void BoardLink_PutU32(uint8_t* data, uint8_t index, uint32_t value)
    {
        if ((data == nullptr) || (index > 4U))
        {
            return;
        }

        data[index] = static_cast<uint8_t>(value);
        data[index + 1U] = static_cast<uint8_t>(value >> 8);
        data[index + 2U] = static_cast<uint8_t>(value >> 16);
        data[index + 3U] = static_cast<uint8_t>(value >> 24);
    }

    uint16_t BoardLink_GetU16(const uint8_t* data, uint8_t index)
    {
        if ((data == nullptr) || (index > 6U))
        {
            return 0U;
        }

        return static_cast<uint16_t>(data[index]) |
               static_cast<uint16_t>(data[index + 1U] << 8);
    }

    int16_t BoardLink_GetI16(const uint8_t* data, uint8_t index)
    {
        return static_cast<int16_t>(BoardLink_GetU16(data, index));
    }

    uint32_t BoardLink_GetU32(const uint8_t* data, uint8_t index)
    {
        if ((data == nullptr) || (index > 4U))
        {
            return 0U;
        }

        return static_cast<uint32_t>(data[index]) |
               static_cast<uint32_t>(data[index + 1U] << 8) |
               static_cast<uint32_t>(data[index + 2U] << 16) |
               static_cast<uint32_t>(data[index + 3U] << 24);
    }
}  // namespace

BoardLink_GimbalToChassis::BoardLink_GimbalToChassis()
{
    Clear();
}

void BoardLink_GimbalToChassis::Clear()
{
    bus_ = CAN_TYPE_1;
    memset(tx_items_, 0, sizeof(tx_items_));
    memset(rx_items_, 0, sizeof(rx_items_));
    tx_count_ = 0U;
    rx_count_ = 0U;
    initialized_ = 0U;
}

void BoardLink_GimbalToChassis::Init(CanType_e bus)
{
    Clear();
    bus_ = bus;
    initialized_ = 1U;
}

uint8_t BoardLink_GimbalToChassis::RegisterTx(uint32_t id, uint16_t period_ms, BoardLinkPackFn pack, void* user)
{
    if ((initialized_ == 0U) || (pack == nullptr) || (tx_count_ >= BOARDLINK_MAX_TX_ITEMS))
    {
        return BOARDLINK_INVALID_INDEX;
    }

    BoardLinkTxItem_t* item = &tx_items_[tx_count_];
    item->id = id;
    item->period_ms = period_ms;
    item->last_tx_ms = 0U;
    item->user = user;
    item->pack = pack;
    item->enable = 1U;

    tx_count_++;
    return static_cast<uint8_t>(tx_count_ - 1U);
}

uint8_t BoardLink_GimbalToChassis::RegisterRx(uint32_t id, uint16_t timeout_ms, BoardLinkUnpackFn unpack, void* user)
{
    if ((initialized_ == 0U) || (unpack == nullptr) || (rx_count_ >= BOARDLINK_MAX_RX_ITEMS))
    {
        return BOARDLINK_INVALID_INDEX;
    }

    BoardLinkRxItem_t* item = &rx_items_[rx_count_];
    memset(item, 0, sizeof(*item));

    item->id = id;
    item->timeout_ms = timeout_ms;
    item->last_rx_ms = HAL_GetTick();
    item->online = 0U;
    item->enable = 1U;
    item->user = user;
    item->unpack = unpack;

    item->can.bus = bus_;
    item->can.rx_id = id;
    item->can.tx_id = 0U;
    item->can.is_ext = 0U;
    item->can.device_ptr = item;
    item->can.rx_callback = BoardLink_GimbalToChassis::RxCallback;
    item->can.offline_callback = BoardLink_GimbalToChassis::OfflineCallback;
    item->can.offline_timeout_ms = timeout_ms;

    CAN_RegisterDevice(&item->can);

    rx_count_++;
    return static_cast<uint8_t>(rx_count_ - 1U);
}

void BoardLink_GimbalToChassis::Service(uint32_t now_ms)
{
    if (initialized_ == 0U)
    {
        return;
    }
    for (uint8_t i = 0U; i < tx_count_; ++i)
    {
        BoardLinkTxItem_t* item = &tx_items_[i];

        if ((item->enable == 0U) || (item->pack == nullptr))
        {
            continue;
        }

        if ((item->period_ms != 0U) && ((now_ms - item->last_tx_ms) < item->period_ms))
        {
            continue;
        }

        uint8_t data[8] = {0};
        uint8_t len = item->pack(item->user, data);

        if (BoardLink_IsValidLen(len) == 0U)
        {
            len = 8U;
        }

        if (len > 0U)
        {
            (void)CAN_SendFrame(bus_, item->id, 0U, data, len);
        }

        item->last_tx_ms = now_ms;
    }
}

uint8_t BoardLink_GimbalToChassis::IsRxOnline(uint32_t id) const
{
    for (uint8_t i = 0U; i < rx_count_; ++i)
    {
        if ((rx_items_[i].enable != 0U) && (rx_items_[i].id == id))
        {
            return rx_items_[i].online;
        }
    }

    return 0U;
}

uint8_t BoardLink_GimbalToChassis::IsAnyRxOnline() const
{
    for (uint8_t i = 0U; i < rx_count_; ++i)
    {
        if ((rx_items_[i].enable != 0U) && (rx_items_[i].online != 0U))
        {
            return 1U;
        }
    }

    return 0U;
}

void BoardLink_GimbalToChassis::RxCallback(void* device, const CAN_Frame_t* frame)
{
    if ((device == nullptr) || (frame == nullptr))
    {
        return;
    }

    BoardLinkRxItem_t* item = static_cast<BoardLinkRxItem_t*>(device);

    if ((item->enable == 0U) || (item->unpack == nullptr))
    {
        return;
    }

    item->online = 1U;
    item->last_rx_ms = HAL_GetTick();

    uint8_t len = frame->dlc;
    if (len > 8U)
    {
        len = 8U;
    }

    item->unpack(item->user, frame->data, len);
}

void BoardLink_GimbalToChassis::OfflineCallback(void* device)
{
    if (device == nullptr)
    {
        return;
    }

    BoardLinkRxItem_t* item = static_cast<BoardLinkRxItem_t*>(device);
    item->online = 0U;
}

/* ===================== Chassis -> Gimbal ===================== */

BoardLink_ChassisToGimbal::BoardLink_ChassisToGimbal()
{
    Clear();
}

void BoardLink_ChassisToGimbal::Clear()
{
    bus_ = CAN_TYPE_1;
    memset(tx_items_, 0, sizeof(tx_items_));
    memset(rx_items_, 0, sizeof(rx_items_));
    tx_count_ = 0U;
    rx_count_ = 0U;
    initialized_ = 0U;
}

void BoardLink_ChassisToGimbal::Init(CanType_e bus)
{
    Clear();
    bus_ = bus;
    initialized_ = 1U;
}

uint8_t BoardLink_ChassisToGimbal::RegisterTx(uint32_t id, uint16_t period_ms, BoardLinkPackFn pack, void* user)
{
    if ((initialized_ == 0U) || (pack == nullptr) || (tx_count_ >= BOARDLINK_MAX_TX_ITEMS))
    {
        return BOARDLINK_INVALID_INDEX;
    }

    BoardLinkTxItem_t* item = &tx_items_[tx_count_];
    item->id = id;
    item->period_ms = period_ms;
    item->last_tx_ms = 0U;
    item->user = user;
    item->pack = pack;
    item->enable = 1U;

    tx_count_++;
    return static_cast<uint8_t>(tx_count_ - 1U);
}

uint8_t BoardLink_ChassisToGimbal::RegisterRx(uint32_t id, uint16_t timeout_ms, BoardLinkUnpackFn unpack, void* user)
{
    if ((initialized_ == 0U) || (unpack == nullptr) || (rx_count_ >= BOARDLINK_MAX_RX_ITEMS))
    {
        return BOARDLINK_INVALID_INDEX;
    }

    BoardLinkRxItem_t* item = &rx_items_[rx_count_];
    memset(item, 0, sizeof(*item));

    item->id = id;
    item->timeout_ms = timeout_ms;
    item->last_rx_ms = HAL_GetTick();
    item->online = 0U;
    item->enable = 1U;
    item->user = user;
    item->unpack = unpack;

    item->can.bus = bus_;
    item->can.rx_id = id;
    item->can.tx_id = 0U;
    item->can.is_ext = 0U;
    item->can.device_ptr = item;
    item->can.rx_callback = BoardLink_ChassisToGimbal::RxCallback;
    item->can.offline_callback = BoardLink_ChassisToGimbal::OfflineCallback;
    item->can.offline_timeout_ms = timeout_ms;

    CAN_RegisterDevice(&item->can);

    rx_count_++;
    return static_cast<uint8_t>(rx_count_ - 1U);
}

void BoardLink_ChassisToGimbal::Service(uint32_t now_ms)
{
    if (initialized_ == 0U)
    {
        return;
    }

    for (uint8_t i = 0U; i < tx_count_; ++i)
    {
        BoardLinkTxItem_t* item = &tx_items_[i];

        if ((item->enable == 0U) || (item->pack == nullptr))
        {
            continue;
        }

        if ((item->period_ms != 0U) && ((now_ms - item->last_tx_ms) < item->period_ms))
        {
            continue;
        }

        uint8_t data[8] = {0};
        uint8_t len = item->pack(item->user, data);

        if (BoardLink_IsValidLen(len) == 0U)
        {
            len = 8U;
        }

        if (len > 0U)
        {
            (void)CAN_SendFrame(bus_, item->id, 0U, data, len);
        }

        item->last_tx_ms = now_ms;
    }
}

uint8_t BoardLink_ChassisToGimbal::IsRxOnline(uint32_t id) const
{
    for (uint8_t i = 0U; i < rx_count_; ++i)
    {
        if ((rx_items_[i].enable != 0U) && (rx_items_[i].id == id))
        {
            return rx_items_[i].online;
        }
    }

    return 0U;
}

uint8_t BoardLink_ChassisToGimbal::IsAnyRxOnline() const
{
    for (uint8_t i = 0U; i < rx_count_; ++i)
    {
        if ((rx_items_[i].enable != 0U) && (rx_items_[i].online != 0U))
        {
            return 1U;
        }
    }

    return 0U;
}

void BoardLink_ChassisToGimbal::RxCallback(void* device, const CAN_Frame_t* frame)
{
    if ((device == nullptr) || (frame == nullptr))
    {
        return;
    }

    BoardLinkRxItem_t* item = static_cast<BoardLinkRxItem_t*>(device);

    if ((item->enable == 0U) || (item->unpack == nullptr))
    {
        return;
    }

    item->online = 1U;
    item->last_rx_ms = HAL_GetTick();

    uint8_t len = frame->dlc;
    if (len > 8U)
    {
        len = 8U;
    }

    item->unpack(item->user, frame->data, len);
}

void BoardLink_ChassisToGimbal::OfflineCallback(void* device)
{
    if (device == nullptr)
    {
        return;
    }

    BoardLinkRxItem_t* item = static_cast<BoardLinkRxItem_t*>(device);
    item->online = 0U;
}
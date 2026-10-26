#include "CANTask.h"

#include <algorithm>
#include <cassert>
#include "CANBusPolicy.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "IRQ.h"
#include "PreciseTime.h"
#include "elog.h"

namespace
{
    constexpr uint32_t NOTIFY_MASK = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL |
                                     FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_FULL |
                                     FDCAN_IT_RX_FIFO1_MESSAGE_LOST | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_WARNING | FDCAN_IT_ERROR_PASSIVE;
    constexpr uint8_t DLC_LENGTHS[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
    constexpr uint32_t DLC_CODES[] = {FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2, FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8, FDCAN_DLC_BYTES_12, FDCAN_DLC_BYTES_16, FDCAN_DLC_BYTES_20, FDCAN_DLC_BYTES_24, FDCAN_DLC_BYTES_32, FDCAN_DLC_BYTES_48, FDCAN_DLC_BYTES_64};

    struct DeviceEntry
    {
        CAN_Device_t* device = nullptr;
        CAN_DeviceRole_e role = CAN_DEVICE_ROLE_GENERIC;
        CAN_RxCallbackEx_t callback = nullptr;
        uint8_t rx_length = 0;
    };
    // 元数据不进入旧公共结构；电机队列不承担 64 字节载荷开销。
    struct ShortRx
    {
        CAN_Frame_t frame;
        uint32_t rx_tick;
        uint8_t is_fd, brs;
    };
    DeviceEntry s_devices[CAN_DEVICE_MAX]{};
    QueueHandle_t s_short_queue = nullptr;
#if CAN_HAS_FD_BOARDLINK
    QueueHandle_t s_long_queue = nullptr;
#endif
    SemaphoreHandle_t s_tx_mutex[CAN_BUS_NUM]{};
    CAN_BusStats_t s_stats[CAN_BUS_NUM]{};
    CAN_ServiceStats_t s_service_stats{};
    bool s_bus_off[CAN_BUS_NUM]{};
    uint32_t s_recover_tick[CAN_BUS_NUM]{};
    uint32_t s_log_tick = 0;
    CAN_BusStats_t s_logged[CAN_BUS_NUM]{};
    bool s_initialized = false;

    bool ValidBus(CanType_e bus)
    {
        return static_cast<uint32_t>(bus) < CAN_BUS_NUM;
    }
    FDCAN_HandleTypeDef* Handle(CanType_e bus)
    {
        FDCAN_HandleTypeDef* const handles[] = {&hfdcan1, &hfdcan2, &hfdcan3};
        return ValidBus(bus) ? handles[bus] : nullptr;
    }
    int BusIndex(FDCAN_HandleTypeDef* handle)
    {
        for (uint32_t index = 0; index < CAN_BUS_NUM; ++index)
            if (Handle(static_cast<CanType_e>(index)) == handle)
                return index;
        return -1;
    }
    bool ValidId(uint32_t id, uint8_t is_ext)
    {
        return is_ext <= 1 && id <= (is_ext ? 0x1FFFFFFFU : 0x7FFU);
    }
    void Increment(uint32_t& value)
    {
        TASK_CRITICAL
        {
            ++value;
        }
    }
    uint8_t Length(uint32_t dlc)
    {
        for (uint32_t index = 0; index < 16; ++index)
            if (DLC_CODES[index] == dlc)
                return DLC_LENGTHS[index];
        return 0xFF;
    }
    uint32_t Dlc(uint8_t length)
    {
        for (uint32_t index = 0; index < 16; ++index)
            if (DLC_LENGTHS[index] == length)
                return DLC_CODES[index];
        return 0xFFFFFFFFU;
    }
    bool RoleAllowed(CanType_e bus, CAN_DeviceRole_e role)
    {
        if (!ValidBus(bus) || role < CAN_DEVICE_ROLE_GENERIC || role > CAN_DEVICE_ROLE_BOARDLINK)
            return false;
        const auto profile = can_policy::CONFIGS[bus].profile;
        return profile == CAN_PROFILE_CLASSIC ||
               (profile == CAN_PROFILE_FD_DM && role == CAN_DEVICE_ROLE_DM) ||
               (profile == CAN_PROFILE_FD_BOARDLINK && role == CAN_DEVICE_ROLE_BOARDLINK);
    }

    bool CreateObjects()
    {
        if (!s_short_queue)
            s_short_queue = xQueueCreate(CAN_RX_QUEUE_LENGTH, sizeof(ShortRx));
        if (!s_short_queue)
            return false;
#if CAN_HAS_FD_BOARDLINK
        if (!s_long_queue)
            s_long_queue = xQueueCreate(CAN_LONG_RX_QUEUE_LENGTH, sizeof(CAN_FrameEx_t));
        if (!s_long_queue)
            return false;
#endif
        for (auto& mutex : s_tx_mutex)
        {
            if (!mutex)
                mutex = xSemaphoreCreateMutex();
            if (!mutex)
                return false;
        }
        return true;
    }

    /** @brief Init：先校验所有通道并规划 RAM，随后统一 HAL_Init，最后才允许 Start。 */
    bool ConfigureBuses()
    {
        if (HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_FDCAN) != CAN_KERNEL_CLOCK_HZ ||
            (FDCAN_CCU->CCFG & FDCANCCU_CCFG_CDIV) != 0U)
        {
            elog_error("CAN", "Unexpected FDCAN clock or divider");
            return false;
        }
        uint64_t offset = 0;
        for (uint32_t index = 0; index < CAN_BUS_NUM; ++index)
        {
            auto* handle = Handle(static_cast<CanType_e>(index));
            if (handle->State != HAL_FDCAN_STATE_READY)
                return false;
            auto& init = handle->Init;
            const auto& config = can_policy::CONFIGS[index];
            const bool fd = config.profile != CAN_PROFILE_CLASSIC;
            init.FrameFormat = fd ? FDCAN_FRAME_FD_BRS : FDCAN_FRAME_CLASSIC;
            init.NominalPrescaler = config.nominal.prescaler;
            init.NominalTimeSeg1 = config.nominal.seg1;
            init.NominalTimeSeg2 = config.nominal.seg2;
            init.NominalSyncJumpWidth = config.nominal.sjw;
            init.DataPrescaler = config.data.prescaler;
            init.DataTimeSeg1 = config.data.seg1;
            init.DataTimeSeg2 = config.data.seg2;
            init.DataSyncJumpWidth = config.data.sjw;
            init.RxFifo0ElmtSize = init.RxFifo1ElmtSize = init.RxBufferSize =
                fd ? FDCAN_DATA_BYTES_64 : FDCAN_DATA_BYTES_8;
            init.TxElmtSize = can_policy::ElementWords(can_policy::Capacity(config));
            init.MessageRAMOffset = static_cast<uint32_t>(offset);
            if (init.StdFiltersNbr == 0 || init.ExtFiltersNbr == 0 || init.StdFiltersNbr > 128 ||
                init.ExtFiltersNbr > 64 || init.RxFifo0ElmtsNbr == 0 || init.RxFifo0ElmtsNbr > 64 ||
                init.RxFifo1ElmtsNbr > 64 || init.RxBuffersNbr > 64 || init.TxEventsNbr > 32 ||
                init.TxFifoQueueElmtsNbr == 0 || init.TxBuffersNbr + uint64_t(init.TxFifoQueueElmtsNbr) > 32)
                return false;
            offset += can_policy::RamWords(init.StdFiltersNbr, init.ExtFiltersNbr, init.RxFifo0ElmtsNbr, init.RxFifo1ElmtsNbr, init.RxBuffersNbr, init.TxEventsNbr, init.TxBuffersNbr, init.TxFifoQueueElmtsNbr, init.RxFifo0ElmtSize, init.TxElmtSize);
            // 当前 HAL 以 BASE + 0x2800 - 4 校验独占末地址，不能只检查 <= 2560 words。
            if (offset * 4U > 0x2800U - 4U)
            {
                elog_error("CAN", "Message RAM overflow at CAN%lu", (unsigned long)(index + 1));
                return false;
            }
        }
        // HAL_Init 会清空本通道 RAM，必须在任意通道开始收发之前完成全部三路。
        for (uint32_t index = 0; index < CAN_BUS_NUM; ++index)
            if (HAL_FDCAN_Init(Handle(static_cast<CanType_e>(index))) != HAL_OK)
                return false;
        return true;
    }

    bool StartBus(FDCAN_HandleTypeDef* handle, uint32_t index)
    {
        FDCAN_FilterTypeDef filter{};
        filter.FilterType = FDCAN_FILTER_MASK;
        filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        filter.IdType = FDCAN_STANDARD_ID;
        if (HAL_FDCAN_ConfigFilter(handle, &filter) != HAL_OK)
            return false;
        filter.IdType = FDCAN_EXTENDED_ID;
        if (HAL_FDCAN_ConfigFilter(handle, &filter) != HAL_OK ||
            HAL_FDCAN_ConfigGlobalFilter(handle, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
            return false;
        const auto& config = can_policy::CONFIGS[index];
        if (config.profile != CAN_PROFILE_CLASSIC)
        {
            if (HAL_FDCAN_ConfigTxDelayCompensation(handle, config.tdc.offset, config.tdc.filter) != HAL_OK ||
                HAL_FDCAN_EnableTxDelayCompensation(handle) != HAL_OK)
                return false;
        }
        else if (HAL_FDCAN_DisableTxDelayCompensation(handle) != HAL_OK)
            return false;
        return HAL_FDCAN_Start(handle) == HAL_OK &&
               HAL_FDCAN_ActivateNotification(handle, NOTIFY_MASK, 0) == HAL_OK;
    }

    /** @brief Task：回调前校验设备约束；回调外持有短临界区，不在其中调用用户代码。 */
    void Dispatch(const CAN_FrameEx_t& frame)
    {
        const uint32_t age = HAL_GetTick() - frame.rx_tick;
        TASK_CRITICAL
        {
            s_stats[frame.bus].max_rx_age_ms = std::max(s_stats[frame.bus].max_rx_age_ms, age);
        }
        for (uint32_t index = 0; index < CAN_DEVICE_MAX; ++index)
        {
            DeviceEntry entry;
            bool deliver = false;
            TASK_CRITICAL
            {
                entry = s_devices[index];
                auto* device = entry.device;
                if (device && device->enable && device->bus == frame.bus && device->rx_id == frame.id &&
                    device->is_ext == frame.is_ext)
                {
                    const bool valid = (!entry.rx_length || entry.rx_length == frame.dlc) &&
                                       (entry.role != CAN_DEVICE_ROLE_DM || (!frame.is_ext && frame.dlc == 8)) &&
                                       (entry.callback || frame.dlc <= 8);
                    if (!valid)
                        ++s_stats[frame.bus].rx_rejected;
                    else if (!device->offline_timeout_ms || age <= device->offline_timeout_ms)
                    {
                        device->last_rx_tick = frame.rx_tick;
                        device->online = 1;
                        deliver = true;
                    }
                }
            }
            if (!deliver)
                continue;
            if (entry.callback)
                entry.callback(entry.device->device_ptr, &frame);
            else if (entry.device->rx_callback)
            {
                CAN_Frame_t short_frame{};
                short_frame.bus = frame.bus;
                short_frame.id = frame.id;
                short_frame.is_ext = frame.is_ext;
                short_frame.dlc = frame.dlc;
                memcpy(short_frame.data, frame.data, frame.dlc);
                entry.device->rx_callback(entry.device->device_ptr, &short_frame);
            }
        }
    }

    /** @brief ISR：仅处理入口时已有的帧。HAL 按 DLC 拷贝，目标必须能容纳 64 字节。 */
    void Receive(FDCAN_HandleTypeDef* handle, uint32_t fifo)
    {
        const int index = BusIndex(handle);
        if (index < 0 || !s_short_queue)
            return;
        const auto bus = static_cast<CanType_e>(index);
        const auto profile = CAN_GetBusProfile(bus);
        const uint32_t count = HAL_FDCAN_GetRxFifoFillLevel(handle, fifo);
        BaseType_t task_woken = pdFALSE;
        for (uint32_t received = 0; received < count; ++received)
        {
            FDCAN_RxHeaderTypeDef header{};
            CAN_FrameEx_t frame{};
            if (HAL_FDCAN_GetRxMessage(handle, fifo, &header, frame.data) != HAL_OK)
            {
                Increment(s_stats[index].rx_hal_errors);
                break;
            }
            frame.bus = bus;
            frame.id = header.Identifier;
            frame.dlc = Length(header.DataLength);
            frame.is_ext = header.IdType == FDCAN_EXTENDED_ID;
            frame.is_fd = header.FDFormat == FDCAN_FD_CAN;
            frame.brs = header.BitRateSwitch == FDCAN_BRS_ON;
            frame.rx_tick = HAL_GetTick();
            const bool valid = header.RxFrameType == FDCAN_DATA_FRAME &&
                               ValidId(frame.id, frame.is_ext) && frame.dlc <= CAN_GetBusPayloadCapacity(bus) &&
                               (profile == CAN_PROFILE_CLASSIC ? !frame.is_fd : (frame.is_fd && frame.brs)) &&
                               (profile != CAN_PROFILE_FD_DM || (!frame.is_ext && frame.dlc == 8));
            if (!valid)
            {
                Increment(s_stats[index].rx_rejected);
                continue;
            }
            QueueHandle_t queue = s_short_queue;
            BaseType_t success;
#if CAN_HAS_FD_BOARDLINK
            if (profile == CAN_PROFILE_FD_BOARDLINK)
            {
                queue = s_long_queue;
                success = xQueueSendFromISR(queue, &frame, &task_woken);
            }
            else
#endif
            {
                ShortRx short_rx{};
                short_rx.frame.bus = bus;
                short_rx.frame.id = frame.id;
                short_rx.frame.is_ext = frame.is_ext;
                short_rx.frame.dlc = frame.dlc;
                memcpy(short_rx.frame.data, frame.data, frame.dlc);
                short_rx.rx_tick = frame.rx_tick;
                short_rx.is_fd = frame.is_fd;
                short_rx.brs = frame.brs;
                success = xQueueSendFromISR(queue, &short_rx, &task_woken);
            }
            if (success != pdTRUE)
                Increment(s_stats[index].rx_dropped);
            const uint32_t depth = uxQueueMessagesWaitingFromISR(queue);
            TASK_CRITICAL
            {
                s_stats[index].rx_queue_high_water = std::max(s_stats[index].rx_queue_high_water, depth);
            }
        }
        portYIELD_FROM_ISR(task_woken);
    }

    void Recover()
    {
        const uint32_t now = HAL_GetTick();
        for (uint32_t index = 0; index < CAN_BUS_NUM; ++index)
        {
            bool pending;
            TASK_CRITICAL
            {
                pending = s_bus_off[index];
            }
            if (!pending || now - s_recover_tick[index] < 50U)
                continue;
            if (xSemaphoreTake(s_tx_mutex[index], 0) != pdTRUE)
                continue;
            s_recover_tick[index] = now;
            auto* handle = Handle(static_cast<CanType_e>(index));
            // READY 表示上次已 Stop 而 Start 失败；重试不能被重复 Stop 的错误阻断。
            // 先取走本次请求；恢复期间新到达的 BusOff 中断必须留到下轮处理。
            TASK_CRITICAL
            {
                s_bus_off[index] = false;
            }
            bool success = handle->State == HAL_FDCAN_STATE_READY || HAL_FDCAN_Stop(handle) == HAL_OK;
            success = success && HAL_FDCAN_Start(handle) == HAL_OK;
            success = success && HAL_FDCAN_ActivateNotification(handle, NOTIFY_MASK, 0) == HAL_OK;
            if (!success)
            {
                TASK_CRITICAL
                {
                    s_bus_off[index] = true;
                }
                Increment(s_stats[index].recovery_failed);
            }
            xSemaphoreGive(s_tx_mutex[index]);
        }
    }
    void CheckOffline()
    {
        const uint32_t now = HAL_GetTick();
        for (uint32_t index = 0; index < CAN_DEVICE_MAX; ++index)
        {
            CAN_Device_t* offline = nullptr;
            TASK_CRITICAL
            {
                auto* device = s_devices[index].device;
                if (device && device->enable && device->online && device->offline_timeout_ms &&
                    now - device->last_rx_tick > device->offline_timeout_ms)
                {
                    device->online = 0;
                    offline = device;
                }
            }
            if (offline && offline->offline_callback)
                offline->offline_callback(offline->device_ptr);
        }
    }
    void LogStats()
    {
        if (HAL_GetTick() - s_log_tick < 1000U)
            return;
        s_log_tick = HAL_GetTick();
        for (uint32_t index = 0; index < CAN_BUS_NUM; ++index)
        {
            CAN_BusStats_t stats{};
            CAN_GetBusStats(static_cast<CanType_e>(index), &stats);
            const auto& prev = s_logged[index];
            if (stats.rx_dropped != prev.rx_dropped || stats.rx_rejected != prev.rx_rejected ||
                stats.rx_hw_lost != prev.rx_hw_lost || stats.rx_hal_errors != prev.rx_hal_errors ||
                stats.tx_busy != prev.tx_busy || stats.tx_rejected != prev.tx_rejected ||
                stats.tx_hal_errors != prev.tx_hal_errors || stats.recovery_failed != prev.recovery_failed ||
                stats.last_error_code != prev.last_error_code)
            {
                elog_warn("CAN", "CAN%lu drop=%lu reject=%lu hwloss=%lu rxerr=%lu busy=%lu txreject=%lu txerr=%lu recovery=%lu lec=%lu", (unsigned long)(index + 1), (unsigned long)stats.rx_dropped, (unsigned long)stats.rx_rejected, (unsigned long)stats.rx_hw_lost, (unsigned long)stats.rx_hal_errors, (unsigned long)stats.tx_busy, (unsigned long)stats.tx_rejected, (unsigned long)stats.tx_hal_errors, (unsigned long)stats.recovery_failed, (unsigned long)stats.last_error_code);
            }
            s_logged[index] = stats;
        }
    }

    /** @brief Init/Task 共用发送；禁止 ISR/临界区调用，成功只表示硬件接收请求。 */
    uint8_t Send(CanType_e bus, uint32_t id, uint8_t is_ext, const uint8_t* data, uint8_t len, bool fd, uint32_t wait_ms)
    {
        if (!ValidBus(bus))
            return 0;
        if (!s_initialized || !data || !ValidId(id, is_ext) || !can_policy::LegalLength(len) ||
            len > CAN_GetBusPayloadCapacity(bus) || (!fd && CAN_GetBusProfile(bus) != CAN_PROFILE_CLASSIC))
        {
            Increment(s_stats[bus].tx_rejected);
            return 0;
        }
        const bool running = xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
        if (running && xSemaphoreTake(s_tx_mutex[bus], pdMS_TO_TICKS(wait_ms)) != pdTRUE)
        {
            Increment(s_stats[bus].tx_busy);
            return 0;
        }
        auto* handle = Handle(bus);
        uint8_t success = 0;
        bool pending;
        TASK_CRITICAL
        {
            pending = s_bus_off[bus];
        }
        if (pending || HAL_FDCAN_GetTxFifoFreeLevel(handle) == 0)
            Increment(s_stats[bus].tx_busy);
        else
        {
            FDCAN_TxHeaderTypeDef header{};
            header.Identifier = id;
            header.IdType = is_ext ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
            header.TxFrameType = FDCAN_DATA_FRAME;
            header.DataLength = Dlc(len);
            header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
            header.FDFormat = fd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
            header.BitRateSwitch = fd ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
            header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
            // HAL 按 4 字节读取；零填充私有副本，避免读取调用者数组边界之外。
            alignas(4) uint8_t staged[64]{};
            memcpy(staged, data, len);
            if (HAL_FDCAN_AddMessageToTxFifoQ(handle, &header, staged) == HAL_OK)
                success = 1;
            else
                Increment(s_stats[bus].tx_hal_errors);
        }
        if (running)
            xSemaphoreGive(s_tx_mutex[bus]);
        return success;
    }
    uint8_t SendDevice(const CAN_Device_t* device, const uint8_t* data, uint8_t len, uint32_t wait_ms)
    {
        if (!device || !ValidBus(device->bus))
            return 0;
        const auto bus = device->bus;
        const bool fd = CAN_GetBusProfile(bus) != CAN_PROFILE_CLASSIC;
        if (fd)
        {
            bool allowed = false;
            TASK_CRITICAL
            {
                for (const auto& entry : s_devices)
                    if (entry.device == device && device->enable && RoleAllowed(bus, entry.role))
                    {
                        allowed = entry.role != CAN_DEVICE_ROLE_DM || !device->is_ext;
                        break;
                    }
            }
            if (!allowed)
            {
                Increment(s_stats[bus].tx_rejected);
                return 0;
            }
        }
        // 经典总线保持旧行为：发送不要求注册或 enable；旧调用者无需迁移。
        return Send(bus, device->tx_id, device->is_ext, data, len, fd, wait_ms);
    }
}  // namespace

uint8_t CAN_Init(void)
{
    if (s_initialized)
        return 0;  // 不能运行中清空共享 RAM 或注册表。
    if (!CreateObjects() || !ConfigureBuses())
    {
        elog_error("CAN", "CAN initialization failed");
        return 0;
    }
    xQueueReset(s_short_queue);
#if CAN_HAS_FD_BOARDLINK
    xQueueReset(s_long_queue);
#endif
    for (auto& entry : s_devices)
        entry = {};
    memset(s_stats, 0, sizeof(s_stats));
    for (uint32_t index = 0; index < CAN_BUS_NUM; ++index)
    {
        if (!StartBus(Handle(static_cast<CanType_e>(index)), index))
        {
            for (uint32_t stop = 0; stop <= index; ++stop)
            {
                auto* handle = Handle(static_cast<CanType_e>(stop));
                HAL_FDCAN_DeactivateNotification(handle, NOTIFY_MASK);
                if (handle->State == HAL_FDCAN_STATE_BUSY)
                    HAL_FDCAN_Stop(handle);
            }
            elog_error("CAN", "CAN%lu start failed", (unsigned long)(index + 1));
            return 0;
        }
    }
    s_initialized = true;
    return 1;
}

CanType_e CAN_ChannelToType(uint8_t channel)
{
    return channel >= 1 && channel <= 3 ? static_cast<CanType_e>(channel - 1) : CAN_TYPE_1;
}
uint8_t CAN_GetBusProfile(CanType_e bus)
{
    return ValidBus(bus) ? can_policy::CONFIGS[bus].profile : CAN_INVALID_INDEX;
}
uint8_t CAN_GetBusPayloadCapacity(CanType_e bus)
{
    return ValidBus(bus) ? can_policy::Capacity(can_policy::CONFIGS[bus]) : 0;
}
uint8_t CAN_RegisterDevice(CAN_Device_t* device)
{
    return CAN_RegisterDeviceEx(device, CAN_DEVICE_ROLE_GENERIC);
}
uint8_t CAN_RegisterDeviceEx(CAN_Device_t* device, CAN_DeviceRole_e role, CAN_RxCallbackEx_t callback, uint8_t rx_length)
{
    if (!device || !RoleAllowed(device->bus, role) || !ValidId(device->rx_id, device->is_ext) ||
        !ValidId(device->tx_id, device->is_ext) || (callback && device->rx_callback) ||
        (role == CAN_DEVICE_ROLE_DM && (device->is_ext || (rx_length && rx_length != 8))) ||
        !can_policy::LegalLength(rx_length) || rx_length > CAN_GetBusPayloadCapacity(device->bus) ||
        (!callback && rx_length > 8))
    {
        elog_error("CAN", "Invalid device: bus=%u role=%u rx=%lu tx=%lu", device ? (unsigned)device->bus + 1 : 0, (unsigned)role, device ? (unsigned long)device->rx_id : 0, device ? (unsigned long)device->tx_id : 0);
        return CAN_INVALID_INDEX;
    }
    uint8_t slot = CAN_INVALID_INDEX;
    TASK_CRITICAL
    {
        for (uint32_t index = 0; index < CAN_DEVICE_MAX; ++index)
            if (s_devices[index].device == device)
            {
                slot = index;
                break;
            }
        if (slot == CAN_INVALID_INDEX)
            for (uint32_t index = 0; index < CAN_DEVICE_MAX; ++index)
                if (!s_devices[index].device)
                {
                    slot = index;
                    break;
                }
        if (slot != CAN_INVALID_INDEX)
        {
            s_devices[slot] = {device, role, callback, rx_length};
            device->enable = 1;
            device->online = 0;
            device->last_rx_tick = HAL_GetTick();
        }
    }
    if (slot == CAN_INVALID_INDEX)
        elog_error("CAN", "Device table full");
    return slot;
}
void CAN_UnregisterDevice(CAN_Device_t* device)
{
    if (!device)
        return;
    TASK_CRITICAL
    {
        for (auto& entry : s_devices)
            if (entry.device == device)
            {
                device->enable = 0;
                device->online = 0;
                entry = {};
                break;
            }
    }
}
uint8_t CAN_SendFrame(CanType_e bus, uint32_t id, uint8_t is_ext, const uint8_t* data, uint8_t len)
{
    return Send(bus, id, is_ext, data, len, false, CAN_TX_MUTEX_TIMEOUT_MS);
}
uint8_t CAN_TrySendFrame(CanType_e bus, uint32_t id, uint8_t is_ext, const uint8_t* data, uint8_t len)
{
    return Send(bus, id, is_ext, data, len, false, 0);
}
uint8_t CAN_SendDevice(const CAN_Device_t* device, const uint8_t* data, uint8_t len)
{
    return SendDevice(device, data, len, CAN_TX_MUTEX_TIMEOUT_MS);
}
uint8_t CAN_TrySendDevice(const CAN_Device_t* device, const uint8_t* data, uint8_t len)
{
    return SendDevice(device, data, len, 0);
}
void CAN_Service(uint32_t wait_ms)
{
    const uint32_t started = DWT->CYCCNT;
    ShortRx short_rx{};
    for (uint32_t count = 0; count < CAN_SHORT_RX_SERVICE_BUDGET; ++count)
    {
        if (!s_short_queue || xQueueReceive(s_short_queue, &short_rx, count == 0 ? pdMS_TO_TICKS(wait_ms) : 0) != pdTRUE)
            break;
        CAN_FrameEx_t frame{};
        frame.bus = short_rx.frame.bus;
        frame.id = short_rx.frame.id;
        frame.is_ext = short_rx.frame.is_ext;
        frame.dlc = short_rx.frame.dlc;
        memcpy(frame.data, short_rx.frame.data, frame.dlc);
        frame.rx_tick = short_rx.rx_tick;
        frame.is_fd = short_rx.is_fd;
        frame.brs = short_rx.brs;
        Dispatch(frame);
    }
#if CAN_HAS_FD_BOARDLINK
    CAN_FrameEx_t frame{};
    for (uint32_t count = 0; count < CAN_LONG_RX_SERVICE_BUDGET; ++count)
    {
        if (!s_long_queue || xQueueReceive(s_long_queue, &frame, 0) != pdTRUE)
            break;
        Dispatch(frame);
    }
#endif
    if (s_initialized)
        Recover();
    CheckOffline();
    LogStats();
    const uint32_t elapsed = static_cast<uint32_t>(uint64_t(DWT->CYCCNT - started) * 1000000U / SystemCoreClock);
    TASK_CRITICAL
    {
        s_service_stats.max_service_us = std::max(s_service_stats.max_service_us, elapsed);
    }
}
uint8_t CAN_IsDeviceOnline(const CAN_Device_t* device)
{
    uint8_t online = 0;
    TASK_CRITICAL
    {
        if (device)
            online = device->online;
    }
    return online;
}
uint8_t CAN_GetBusStats(CanType_e bus, CAN_BusStats_t* stats)
{
    if (!ValidBus(bus) || !stats)
        return 0;
    TASK_CRITICAL
    {
        *stats = s_stats[bus];
    }
    return 1;
}
void CAN_GetServiceStats(CAN_ServiceStats_t* stats)
{
    if (stats)
    {
        TASK_CRITICAL
        {
            *stats = s_service_stats;
        }
    }
}
void CAN_RecordTaskDuration(uint32_t duration_us)
{
    TASK_CRITICAL
    {
        s_service_stats.max_task_us = std::max(s_service_stats.max_task_us, duration_us);
    }
}

extern "C" void __attribute__((stack_protect)) HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* handle, uint32_t events)
{
    const int index = BusIndex(handle);
    if (index < 0)
        return;
    if (events & FDCAN_IT_RX_FIFO0_MESSAGE_LOST)
        Increment(s_stats[index].rx_hw_lost);
    if (events & (FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_FULL | FDCAN_IT_RX_FIFO0_MESSAGE_LOST))
        Receive(handle, FDCAN_RX_FIFO0);
}
extern "C" void __attribute__((stack_protect)) HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef* handle, uint32_t events)
{
    const int index = BusIndex(handle);
    if (index < 0)
        return;
    if (events & FDCAN_IT_RX_FIFO1_MESSAGE_LOST)
        Increment(s_stats[index].rx_hw_lost);
    if (events & (FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_FULL | FDCAN_IT_RX_FIFO1_MESSAGE_LOST))
        Receive(handle, FDCAN_RX_FIFO1);
}
extern "C" void __attribute__((stack_protect)) HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef* handle, uint32_t events)
{
    const int index = BusIndex(handle);
    if (index >= 0 && (events & FDCAN_IT_BUS_OFF))
    {
        TASK_CRITICAL
        {
            s_bus_off[index] = true;
        }
    }
}
extern "C" void __attribute__((stack_protect)) HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef* handle)
{
    const int index = BusIndex(handle);
    FDCAN_ProtocolStatusTypeDef status{};
    if (index < 0 || HAL_FDCAN_GetProtocolStatus(handle, &status) != HAL_OK)
        return;
    TASK_CRITICAL
    {
        if (status.BusOff)
            s_bus_off[index] = true;
        if (status.LastErrorCode != FDCAN_PROTOCOL_ERROR_NONE && status.LastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE)
            s_stats[index].last_error_code = status.LastErrorCode;
    }
}

#include "CANTask.h"

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include "elog.h"
#include "Debug_Config.h"
#include <cassert>

namespace
{
    constexpr uint32_t kCanNotifyMask =
        FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
        FDCAN_IT_RX_FIFO0_FULL |
        FDCAN_IT_RX_FIFO0_MESSAGE_LOST |
        FDCAN_IT_RX_FIFO1_NEW_MESSAGE |
        FDCAN_IT_RX_FIFO1_FULL |
        FDCAN_IT_RX_FIFO1_MESSAGE_LOST |
        FDCAN_IT_BUS_OFF |
        FDCAN_IT_ERROR_WARNING |
        FDCAN_IT_ERROR_PASSIVE;

    CAN_Device_t* s_can_device_list[CAN_DEVICE_MAX] = {0};
    QueueHandle_t s_can_rx_queue = nullptr;
    SemaphoreHandle_t s_can_tx_mutex[CAN_BUS_NUM] = {nullptr, nullptr, nullptr};
    volatile uint8_t s_can_bus_off_pending[CAN_BUS_NUM] = {0U, 0U, 0U};
    uint32_t s_last_bus_off_recover_tick[CAN_BUS_NUM] = {0U, 0U, 0U};
    uint32_t s_last_bus_off_log_tick[CAN_BUS_NUM] = {0U, 0U, 0U};
    bool s_tx_fifo_full_flag[CAN_BUS_NUM] = {false, false, false};
    uint32_t s_last_tx_log_tick[CAN_BUS_NUM] = {0U, 0U, 0U};
    uint32_t s_error_code[CAN_BUS_NUM] = {0U, 0U, 0U};
    uint32_t s_last_error_log_tick[CAN_BUS_NUM] = {0U, 0U, 0U};
    constexpr uint32_t MIN_LOG_DURATION = 1000;

    static FDCAN_HandleTypeDef* CAN_GetHandle(CanType_e bus)
    {
        switch (bus)
        {
            case CAN_TYPE_1:
                return &hfdcan1;

            case CAN_TYPE_2:
                return &hfdcan2;

            case CAN_TYPE_3:
                return &hfdcan3;

            default:
                return nullptr;
        }
    }

    static uint8_t CAN_TryGetBusFromHandle(FDCAN_HandleTypeDef* hfdcan, CanType_e* bus)
    {
        if ((hfdcan == nullptr) || (bus == nullptr))
        {
            return 0U;
        }

        if (hfdcan == &hfdcan1)
        {
            *bus = CAN_TYPE_1;
            return 1U;
        }

        if (hfdcan == &hfdcan2)
        {
            *bus = CAN_TYPE_2;
            return 1U;
        }

        if (hfdcan == &hfdcan3)
        {
            *bus = CAN_TYPE_3;
            return 1U;
        }

        return 0U;
    }

    static uint8_t CAN_GetBusIndex(CanType_e bus)
    {
        switch (bus)
        {
            case CAN_TYPE_1:
                return 0U;

            case CAN_TYPE_2:
                return 1U;

            case CAN_TYPE_3:
                return 2U;

            default:
                return 0U;
        }
    }

    static uint8_t CAN_GetBusIndexByHandle(FDCAN_HandleTypeDef* hfdcan)
    {
        if (hfdcan == &hfdcan1)
        {
            return 0U;
        }

        if (hfdcan == &hfdcan2)
        {
            return 1U;
        }

        return 2U;
    }

    static uint8_t CAN_DlcToLength(uint32_t dlc)
    {
        switch (dlc)
        {
            case FDCAN_DLC_BYTES_0:
                return 0U;
            case FDCAN_DLC_BYTES_1:
                return 1U;
            case FDCAN_DLC_BYTES_2:
                return 2U;
            case FDCAN_DLC_BYTES_3:
                return 3U;
            case FDCAN_DLC_BYTES_4:
                return 4U;
            case FDCAN_DLC_BYTES_5:
                return 5U;
            case FDCAN_DLC_BYTES_6:
                return 6U;
            case FDCAN_DLC_BYTES_7:
                return 7U;
            case FDCAN_DLC_BYTES_8:
                return 8U;
            default:
                return 8U;
        }
    }

    static uint32_t CAN_LengthToDlc(uint8_t len)
    {
        switch (len)
        {
            case 0U:
                return FDCAN_DLC_BYTES_0;
            case 1U:
                return FDCAN_DLC_BYTES_1;
            case 2U:
                return FDCAN_DLC_BYTES_2;
            case 3U:
                return FDCAN_DLC_BYTES_3;
            case 4U:
                return FDCAN_DLC_BYTES_4;
            case 5U:
                return FDCAN_DLC_BYTES_5;
            case 6U:
                return FDCAN_DLC_BYTES_6;
            case 7U:
                return FDCAN_DLC_BYTES_7;
            default:
                return FDCAN_DLC_BYTES_8;
        }
    }

    static uint8_t CAN_CreateRtosObjects(void)
    {
        if (s_can_rx_queue == nullptr)
        {
            s_can_rx_queue = xQueueCreate(CAN_RX_QUEUE_LENGTH, sizeof(CAN_Frame_t));
            if (s_can_rx_queue == nullptr)
            {
                return 0U;
            }
        }

        for (uint8_t i = 0U; i < CAN_BUS_NUM; ++i)
        {
            if (s_can_tx_mutex[i] == nullptr)
            {
                s_can_tx_mutex[i] = xSemaphoreCreateMutex();
                if (s_can_tx_mutex[i] == nullptr)
                {
                    return 0U;
                }
            }
        }

        return 1U;
    }

    static uint8_t CAN_ConfigAcceptAllFilter(FDCAN_HandleTypeDef* hfdcan)
    {
        FDCAN_FilterTypeDef std_filter;
        memset(&std_filter, 0, sizeof(std_filter));

        std_filter.IdType = FDCAN_STANDARD_ID;
        std_filter.FilterIndex = 0U;
        std_filter.FilterType = FDCAN_FILTER_MASK;
        std_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        std_filter.FilterID1 = 0x000U;
        std_filter.FilterID2 = 0x000U;

        if (HAL_FDCAN_ConfigFilter(hfdcan, &std_filter) != HAL_OK)
        {
            return 0U;
        }

        FDCAN_FilterTypeDef ext_filter;
        memset(&ext_filter, 0, sizeof(ext_filter));

        ext_filter.IdType = FDCAN_EXTENDED_ID;
        ext_filter.FilterIndex = 0U;
        ext_filter.FilterType = FDCAN_FILTER_MASK;
        ext_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        ext_filter.FilterID1 = 0x00000000U;
        ext_filter.FilterID2 = 0x00000000U;

        if (HAL_FDCAN_ConfigFilter(hfdcan, &ext_filter) != HAL_OK)
        {
            return 0U;
        }

        if (HAL_FDCAN_ConfigGlobalFilter(hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
        {
            return 0U;
        }

        return 1U;
    }

    static uint8_t CAN_StartOneBus(FDCAN_HandleTypeDef* hfdcan)
    {
        if (hfdcan == nullptr)
        {
            return 0U;
        }

        if (CAN_ConfigAcceptAllFilter(hfdcan) == 0U)
        {
            return 0U;
        }

        if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
        {
            return 0U;
        }

        if (HAL_FDCAN_ActivateNotification(hfdcan, kCanNotifyMask, 0U) != HAL_OK)
        {
            return 0U;
        }

        return 1U;
    }

    static void CAN_DispatchFrame(const CAN_Frame_t* frame)
    {
        if (frame == nullptr)
        {
            return;
        }

        for (uint32_t i = 0U; i < CAN_DEVICE_MAX; ++i)
        {
            CAN_Device_t* device = s_can_device_list[i];

            if (device == nullptr)
            {
                continue;
            }

            if (device->enable == 0U)
            {
                continue;
            }

            if (device->bus != frame->bus)
            {
                continue;
            }

            if (device->is_ext != frame->is_ext)
            {
                continue;
            }

            if (device->rx_id != frame->id)
            {
                continue;
            }

            device->last_rx_tick = HAL_GetTick();
            device->online = 1U;

            if (device->rx_callback != nullptr)
            {
                device->rx_callback(device->device_ptr, frame);
            }
        }
    }

    static void CAN_EnqueueRxFrameFromIsr(const CAN_Frame_t* frame)
    {
        if ((frame == nullptr) || (s_can_rx_queue == nullptr))
        {
            return;
        }

        BaseType_t task_woken = pdFALSE;
        (void)xQueueSendFromISR(s_can_rx_queue, frame, &task_woken);
        portYIELD_FROM_ISR(task_woken);
    }

    static void CAN_RxFifoToQueueFromIsr(FDCAN_HandleTypeDef* hfdcan, uint32_t fifo)
    {
        if ((hfdcan == nullptr) || (s_can_rx_queue == nullptr))
        {
            return;
        }

        CanType_e bus = CAN_TYPE_1;
        if (CAN_TryGetBusFromHandle(hfdcan, &bus) == 0U)
        {
            return;
        }

        while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, fifo) > 0U)
        {
            FDCAN_RxHeaderTypeDef rx_header;
            uint8_t rx_data[8] = {0};

            if (HAL_FDCAN_GetRxMessage(hfdcan, fifo, &rx_header, rx_data) != HAL_OK)
            {
                break;
            }

            CAN_Frame_t frame;
            memset(&frame, 0, sizeof(frame));

            frame.bus = bus;
            frame.id = rx_header.Identifier;
            frame.is_ext = (rx_header.IdType == FDCAN_EXTENDED_ID) ? 1U : 0U;
            frame.dlc = CAN_DlcToLength(rx_header.DataLength);

            if (frame.dlc > 8U)
            {
                frame.dlc = 8U;
            }

            memcpy(frame.data, rx_data, frame.dlc);
            CAN_EnqueueRxFrameFromIsr(&frame);
        }
    }

    static void CAN_MarkBusOffPendingFromIsr(FDCAN_HandleTypeDef* hfdcan)
    {
        if (hfdcan == nullptr)
        {
            return;
        }

        const uint8_t bus_index = CAN_GetBusIndexByHandle(hfdcan);
        s_can_bus_off_pending[bus_index] = 1U;
    }

    static void CAN_ProcessBusOffRecovery(void)
    {
        const uint32_t now_tick = HAL_GetTick();

        for (uint8_t i = 0U; i < CAN_BUS_NUM; ++i)
        {
            if (s_can_bus_off_pending[i] == 0U)
            {
                continue;
            }

            if (now_tick - s_last_bus_off_log_tick[i] >= MIN_LOG_DURATION)
            {
                elog_warn("CAN", "CAN%d Bus-Off", (int)(i + 1));

                s_last_bus_off_log_tick[i] = now_tick;
            }

            if ((now_tick - s_last_bus_off_recover_tick[i]) < 50U)
            {
                continue;
            }

            FDCAN_HandleTypeDef* hfdcan = CAN_GetHandle((CanType_e)i);
            if (hfdcan == nullptr)
            {
                continue;
            }

            s_last_bus_off_recover_tick[i] = now_tick;
            s_can_bus_off_pending[i] = 0U;

            (void)HAL_FDCAN_Stop(hfdcan);
            (void)HAL_FDCAN_Start(hfdcan);
            (void)HAL_FDCAN_ActivateNotification(hfdcan, kCanNotifyMask, 0U);
        }
    }

    static void CAN_ProcessOfflineCheck(uint32_t now_ms)
    {
        for (uint32_t i = 0U; i < CAN_DEVICE_MAX; ++i)
        {
            CAN_Device_t* device = s_can_device_list[i];

            if (device == nullptr)
            {
                continue;
            }

            if (device->enable == 0U)
            {
                continue;
            }

            if (device->offline_timeout_ms == 0U)
            {
                continue;
            }

            if ((now_ms - device->last_rx_tick) > device->offline_timeout_ms)
            {
                if (device->online != 0U)
                {
                    device->online = 0U;

                    if (device->offline_callback != nullptr)
                    {
                        device->offline_callback(device->device_ptr);
                    }
                }
            }
        }
    }

    static void CAN_LogTxError()
    {
        for (int i = 0; i < CAN_BUS_NUM; i++)
        {
            if (s_tx_fifo_full_flag[i])
            {
                if (HAL_GetTick() - s_last_tx_log_tick[i] >= 1000)
                {
                    elog_warn("CAN", "CAN%d Tx FIFO full", i + 1);

                    s_tx_fifo_full_flag[i] = false;
                    s_last_tx_log_tick[i] = HAL_GetTick();
                }
            }

            if (s_error_code[i])
            {
                if (HAL_GetTick() - s_last_error_log_tick[i] >= 1000)
                {
                    static const char* CAN_ERROR_MSG[] = {"", "ERROR_STUFF", "ERROR_FORM", "ERROR_ACK", "ERROR_BIT1", "ERROR_BIT0", "ERROR_CRC"};
                    const char* error_msg;
                    if (1 <= s_error_code[i] && s_error_code[i] <= 6)
                        error_msg = CAN_ERROR_MSG[s_error_code[i]];
                    else
                        error_msg = "(unknown error code)";

                    elog_warn("CAN", "CAN%d error: %d %s", i + 1, (int)s_error_code[i], error_msg);

                    s_error_code[i] = 0;
                    s_last_error_log_tick[i] = HAL_GetTick();
                }
            }
        }
    }
}  // namespace

uint8_t CAN_Init(void)
{
    if (CAN_CreateRtosObjects() == 0U)
    {
        return 0U;
    }

    if (s_can_rx_queue != nullptr)
    {
        (void)xQueueReset(s_can_rx_queue);
    }

    taskENTER_CRITICAL();
    memset(s_can_device_list, 0, sizeof(s_can_device_list));
    memset((void*)s_can_bus_off_pending, 0, sizeof(s_can_bus_off_pending));
    memset(s_last_bus_off_recover_tick, 0, sizeof(s_last_bus_off_recover_tick));
    taskEXIT_CRITICAL();

    if (CAN_StartOneBus(&hfdcan1) == 0U)
    {
        return 0U;
    }

    if (CAN_StartOneBus(&hfdcan2) == 0U)
    {
        return 0U;
    }

    if (CAN_StartOneBus(&hfdcan3) == 0U)
    {
        return 0U;
    }

    return 1U;
}

CanType_e CAN_ChannelToType(uint8_t channel)
{
    switch (channel)
    {
        case 1U:
            return CAN_TYPE_1;
        case 2U:
            return CAN_TYPE_2;
        case 3U:
            return CAN_TYPE_3;
        default:
            return CAN_TYPE_1;
    }
}

uint8_t CAN_RegisterDevice(CAN_Device_t* device)
{
    assert(device != nullptr);

    taskENTER_CRITICAL();

    for (uint32_t i = 0U; i < CAN_DEVICE_MAX; ++i)
    {
        if (s_can_device_list[i] == device)
        {
            device->enable = 1U;
            device->online = 0U;
            device->last_rx_tick = HAL_GetTick();
            taskEXIT_CRITICAL();
            return (uint8_t)i;
        }
    }

    for (uint32_t i = 0U; i < CAN_DEVICE_MAX; ++i)
    {
        if (s_can_device_list[i] == nullptr)
        {
            device->enable = 1U;
            device->online = 0U;
            device->last_rx_tick = HAL_GetTick();
            s_can_device_list[i] = device;
            taskEXIT_CRITICAL();
            return (uint8_t)i;
        }
    }

    taskEXIT_CRITICAL();

#ifdef USE_STRICT_CHECK
    assert(false);
#endif
    return CAN_INVALID_INDEX;
}

void CAN_UnregisterDevice(CAN_Device_t* device)
{
    if (device == nullptr)
    {
        return;
    }

    taskENTER_CRITICAL();

    for (uint32_t i = 0U; i < CAN_DEVICE_MAX; ++i)
    {
        if (s_can_device_list[i] == device)
        {
            device->enable = 0U;
            device->online = 0U;
            s_can_device_list[i] = nullptr;
            break;
        }
    }

    taskEXIT_CRITICAL();
}

uint8_t CAN_SendFrame(CanType_e bus, uint32_t id, uint8_t is_ext, const uint8_t* data, uint8_t len)
{
    FDCAN_HandleTypeDef* hfdcan = CAN_GetHandle(bus);

    if ((hfdcan == nullptr) || (data == nullptr) || (len > 8U))
    {
        return 0U;
    }

    const uint8_t bus_index = CAN_GetBusIndex(bus);
    SemaphoreHandle_t mutex = s_can_tx_mutex[bus_index];
    const BaseType_t scheduler_running = (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) ? pdTRUE : pdFALSE;

    if ((scheduler_running != pdFALSE) && (mutex != nullptr))
    {
        if (xSemaphoreTake(mutex, pdMS_TO_TICKS(CAN_TX_MUTEX_TIMEOUT_MS)) != pdTRUE)
        {
            return 0U;
        }
    }

    uint8_t success = 0U;

    do
    {
        if (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
        {
            break;
        }

        FDCAN_TxHeaderTypeDef tx_header;
        memset(&tx_header, 0, sizeof(tx_header));

        tx_header.Identifier = id;
        tx_header.IdType = (is_ext != 0U) ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
        tx_header.TxFrameType = FDCAN_DATA_FRAME;
        tx_header.DataLength = CAN_LengthToDlc(len);
        tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
        tx_header.BitRateSwitch = FDCAN_BRS_OFF;
        tx_header.FDFormat = FDCAN_CLASSIC_CAN;
        tx_header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
        tx_header.MessageMarker = 0U;

        if (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, const_cast<uint8_t*>(data)) != HAL_OK)
        {
            break;
        }

        success = 1U;
    } while (0);

    if ((scheduler_running != pdFALSE) && (mutex != nullptr))
    {
        (void)xSemaphoreGive(mutex);
    }

    if (!success)
    {
        s_tx_fifo_full_flag[bus_index] = true;

        FDCAN_ProtocolStatusTypeDef protocol_status;
        if (HAL_FDCAN_GetProtocolStatus(hfdcan, &protocol_status) == HAL_OK)
        {
            uint32_t err = protocol_status.LastErrorCode;
            if (err != FDCAN_PROTOCOL_ERROR_NONE && err != FDCAN_PROTOCOL_ERROR_NO_CHANGE)
                s_error_code[bus_index] = err;
        }
    }

    return success;
}

uint8_t CAN_SendDevice(const CAN_Device_t* device, const uint8_t* data, uint8_t len)
{
    if (device == nullptr)
    {
        return 0U;
    }

    return CAN_SendFrame(device->bus, device->tx_id, device->is_ext, data, len);
}

void CAN_Service(uint32_t wait_ms)
{
    CAN_Frame_t frame;
    if ((s_can_rx_queue != nullptr) &&
        (xQueueReceive(s_can_rx_queue, &frame, pdMS_TO_TICKS(wait_ms)) == pdTRUE))
    {
        CAN_DispatchFrame(&frame);

        while (xQueueReceive(s_can_rx_queue, &frame, 0U) == pdTRUE)
        {
            CAN_DispatchFrame(&frame);
        }
    }

    const uint32_t now_tick = HAL_GetTick();
    CAN_ProcessBusOffRecovery();
    CAN_ProcessOfflineCheck(now_tick);

    CAN_LogTxError();
}

uint8_t CAN_IsDeviceOnline(const CAN_Device_t* device)
{
    if (device == nullptr)
    {
        return 0U;
    }

    return device->online;
}

extern "C" void __attribute__((stack_protect)) HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo0ITs)
{
    const uint32_t rx_events =
        FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
        FDCAN_IT_RX_FIFO0_FULL |
        FDCAN_IT_RX_FIFO0_MESSAGE_LOST;

    if ((RxFifo0ITs & rx_events) != 0U)
    {
        CAN_RxFifoToQueueFromIsr(hfdcan, FDCAN_RX_FIFO0);
    }
}

extern "C" void __attribute__((stack_protect)) HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef* hfdcan, uint32_t RxFifo1ITs)
{
    const uint32_t rx_events =
        FDCAN_IT_RX_FIFO1_NEW_MESSAGE |
        FDCAN_IT_RX_FIFO1_FULL |
        FDCAN_IT_RX_FIFO1_MESSAGE_LOST;

    if ((RxFifo1ITs & rx_events) != 0U)
    {
        CAN_RxFifoToQueueFromIsr(hfdcan, FDCAN_RX_FIFO1);
    }
}

extern "C" void __attribute__((stack_protect)) HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef* hfdcan, uint32_t ErrorStatusITs)
{
    if ((ErrorStatusITs & FDCAN_IR_BO) != 0U)
    {
        CAN_MarkBusOffPendingFromIsr(hfdcan);
    }
}

extern "C" void __attribute__((stack_protect)) HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef* hfdcan)
{
    FDCAN_ProtocolStatusTypeDef protocol_status;
    memset(&protocol_status, 0, sizeof(protocol_status));

    if (HAL_FDCAN_GetProtocolStatus(hfdcan, &protocol_status) != HAL_OK)
    {
        return;
    }

    if (protocol_status.BusOff != 0U)
    {
        CAN_MarkBusOffPendingFromIsr(hfdcan);
    }

    uint32_t bus_index = CAN_GetBusIndexByHandle(hfdcan);
    uint32_t err = protocol_status.LastErrorCode;
    if (err != FDCAN_PROTOCOL_ERROR_NONE && err != FDCAN_PROTOCOL_ERROR_NO_CHANGE)
        s_error_code[bus_index] = err;
}

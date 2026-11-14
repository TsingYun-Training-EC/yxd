#ifndef BOARD_LINK_H
#define BOARD_LINK_H

#if defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD) || defined(ARM_BOARD)

#include <algorithm>
#include <cassert>
#include <cstring>
#include "CANTask.h"
#include "CANBusPolicy.h"
#include "IRQ.h"
#include "elog.h"

/** @brief 双板通信单向传输。旧的两参数实例化与 8 字节线上格式保持兼容。
 * @tparam FrameBytes 帧字节数（含一个版本字节），必须是合法的 CAN FD 载荷长度。
 * @details Init 配置后固定总线/ID。发送端由单一 Task 服务；接收拼包和 unpack
 * 在 CANTask 中运行，unpack 不得阻塞。跨任务业务数据继续使用 Messaging。
 */
template<typename TData, typename TPackedData, size_t FrameBytes = 8>
class BoardLink
{
public:
    static_assert(FrameBytes >= 8 && can_policy::LegalLength(FrameBytes), "Invalid BoardLink frame size");
    static constexpr size_t PAYLOAD_BYTES = FrameBytes - 1;
    static constexpr size_t FRAME_N = (sizeof(TPackedData) + PAYLOAD_BYTES - 1) / PAYLOAD_BYTES;
    static_assert(FRAME_N <= CAN_DEVICE_MAX, "BoardLink exceeds device table capacity");
    using PackFunc = void(TData& src, TPackedData& dst);
    using UnpackFunc = void(const TPackedData& src, TData& dst);

private:
    static bool Validate(CanType_e bus, uint16_t id_base)
    {
        const uint8_t profile = CAN_GetBusProfile(bus);
        return id_base + FRAME_N - 1 <= 0x7FF && FrameBytes <= CAN_GetBusPayloadCapacity(bus) &&
               (profile == CAN_PROFILE_CLASSIC || profile == CAN_PROFILE_FD_BOARDLINK);
    }
    static void InitFailure()
    {
        elog_error("BoardLink", "Invalid configuration or device registration");
        Error_Handler();
    }

public:
    /** @brief 发送端：固定消息快照；FD 每轮至多提交一片，忙时保留进度。 */
    class Transmitter
    {
    public:
        TData data{};
        CanType_e can_type = CAN_TYPE_1;
        uint16_t can_id_base = 1;
        uint32_t last_transmit_time = 0;
        uint32_t watchdog_threshold = 500;  // 待发消息的最大存活时间，ms
        uint32_t dropped_messages = 0;

    private:
        CAN_Device_t can_devices[FRAME_N]{};
        TPackedData packed_data{};
        uint8_t frame_buf[FRAME_N][FrameBytes]{};
        uint8_t version_id = 0;
        size_t next_frame = 0;
        uint32_t started_at = 0;
        bool pending = false;
        bool initialized = false;

    public:
        /** @brief Init：注册 TX 条目；失败不会留下半注册的本端设备。 */
        void Init()
        {
            if (initialized || !Validate(can_type, can_id_base) || !pack_func)
            {
                InitFailure();
                return;
            }
            for (size_t index = 0; index < FRAME_N; ++index)
            {
                auto& device = can_devices[index];
                device.bus = can_type;
                device.tx_id = can_id_base + index;
                if (CAN_RegisterDeviceEx(&device, CAN_DEVICE_ROLE_BOARDLINK) == CAN_INVALID_INDEX)
                {
                    for (size_t undo = 0; undo < index; ++undo)
                        CAN_UnregisterDevice(&can_devices[undo]);
                    InitFailure();
                    return;
                }
            }
            initialized = true;
        }
        /** @brief Task：失败保留当前分片，过期丢弃后下一轮创建新版本。 */
        void Service(uint32_t now_ms)
        {
            if (!initialized)
                return;
            if (pending && now_ms - started_at > watchdog_threshold)
            {
                pending = false;
                ++dropped_messages;
                return;
            }
            if (!pending)
            {
                pack_func(data, packed_data);
                ++version_id;
                memset(frame_buf, 0, sizeof(frame_buf));
                for (size_t index = 0; index < FRAME_N; ++index)
                {
                    frame_buf[index][0] = version_id;
                    const size_t length = std::min(PAYLOAD_BYTES, sizeof(TPackedData) - index * PAYLOAD_BYTES);
                    memcpy(&frame_buf[index][1], reinterpret_cast<const uint8_t*>(&packed_data) + index * PAYLOAD_BYTES, length);
                }
                pending = true;
                next_frame = 0;
                started_at = now_ms;
            }
            const size_t budget = CAN_GetBusProfile(can_type) == CAN_PROFILE_CLASSIC ? FRAME_N : 1;
            for (size_t sent = 0; sent < budget && next_frame < FRAME_N; ++sent)
            {
                if (!CAN_TrySendDevice(&can_devices[next_frame], frame_buf[next_frame], FrameBytes))
                    return;
                ++next_frame;
            }
            if (next_frame == FRAME_N)
            {
                pending = false;
                TASK_CRITICAL
                {
                    last_transmit_time = now_ms;
                }
            }
        }
    };

    /** @brief 接收端：用位图去重，一个版本只发布一次完整消息。 */
    class Receiver
    {
    public:
        TData data{};
        CanType_e can_type = CAN_TYPE_1;
        uint16_t can_id_base = 1;
        uint32_t watchdog_threshold = 500;
        uint32_t last_received_time = 0;
        uint32_t last_can_rx_time = 0;

    private:
        CAN_Device_t can_devices[FRAME_N]{};
        TPackedData packed_data{};
        uint8_t current_version_id = 0;
        bool seen[FRAME_N]{};
        size_t received_count = 0;
        uint32_t started_at = 0;
        bool collecting = false;
        bool published = false;
        bool ever_received = false;
        bool initialized = false;
        uint32_t last_health_log = 0;

    public:
        void Init()
        {
            if (initialized || !Validate(can_type, can_id_base) || !unpack_func)
            {
                InitFailure();
                return;
            }
            for (size_t index = 0; index < FRAME_N; ++index)
            {
                auto& device = can_devices[index];
                device.bus = can_type;
                device.rx_id = can_id_base + index;
                device.device_ptr = this;
                device.offline_timeout_ms = watchdog_threshold;
                if (CAN_RegisterDeviceEx(&device, CAN_DEVICE_ROLE_BOARDLINK, CAN_RxCallback_Wrapper, FrameBytes) == CAN_INVALID_INDEX)
                {
                    for (size_t undo = 0; undo < index; ++undo)
                        CAN_UnregisterDevice(&can_devices[undo]);
                    InitFailure();
                    return;
                }
            }
            initialized = true;
        }
        bool Online() const
        {
            bool online = false;
            TASK_CRITICAL
            {
                online = ever_received && HAL_GetTick() - last_received_time <= watchdog_threshold;
            }
            return online;
        }
        bool HealthCheck()
        {
            if (Online())
                return true;
            const uint32_t now = HAL_GetTick();
            if (now - last_health_log >= 1000)
            {
                uint32_t last_rx;
                TASK_CRITICAL
                {
                    last_rx = last_can_rx_time;
                }
                elog_warn("BoardLink.R", "BoardLink offline: %s", now - last_rx > watchdog_threshold ? "no CAN Rx" : "incomplete message");
                last_health_log = now;
            }
            return false;
        }

    private:
        void CAN_RxCallback(const CAN_FrameEx_t* frame)
        {
            if (frame->is_ext || frame->dlc != FrameBytes || frame->id < can_id_base || frame->id >= can_id_base + FRAME_N)
                return;
            const uint32_t now = frame->rx_tick;
            TASK_CRITICAL
            {
                last_can_rx_time = now;
            }
            const bool expired = collecting && now - started_at > watchdog_threshold;
            if (!collecting || expired || frame->data[0] != current_version_id)
            {
                current_version_id = frame->data[0];
                memset(seen, 0, sizeof(seen));
                received_count = 0;
                published = false;
                collecting = true;
                started_at = now;
            }
            const size_t index = frame->id - can_id_base;
            if (published || seen[index])
                return;
            const size_t length = std::min(PAYLOAD_BYTES, sizeof(TPackedData) - index * PAYLOAD_BYTES);
            memcpy(reinterpret_cast<uint8_t*>(&packed_data) + index * PAYLOAD_BYTES, &frame->data[1], length);
            seen[index] = true;
            if (++received_count == FRAME_N)
            {
                unpack_func(packed_data, data);
                published = true;
                TASK_CRITICAL
                {
                    last_received_time = now;
                    ever_received = true;
                }
            }
        }
        static void CAN_RxCallback_Wrapper(void* context, const CAN_FrameEx_t* frame)
        {
            static_cast<Receiver*>(context)->CAN_RxCallback(frame);
        }
    };
    inline static PackFunc* pack_func = nullptr;
    inline static UnpackFunc* unpack_func = nullptr;
    BoardLink() = delete;
};

#endif  // Board roles
#endif  // BOARD_LINK_H

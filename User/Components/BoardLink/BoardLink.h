#ifndef BOARD_LINK_H
#define BOARD_LINK_H

#if defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD)

#include <cassert>
#include <cstring>
#include "CANTask.h"
#include "elog.h"

/**
 * @brief 双板通信 (单向)
 * @details Transmitter/Receiver子类为发送端/接收端
 * @tparam TData
 * @tparam TPackedData
 */
template<typename TData, typename TPackedData>
class BoardLink
{
    static constexpr size_t FRAME_N = sizeof(TPackedData) / 7 + (sizeof(TPackedData) % 7 != 0 ? 1 : 0);

public:
    using PackFunc = void(TData& src, TPackedData& dst);          // 数据打包函数
    using UnpackFunc = void(const TPackedData& src, TData& dst);  // 数据解包函数

    /**
     * @brief 双板通信发送端
     */
    class Transmitter
    {
    public:
        TData data{};  // 待发送的数据

        CanType_e can_type = CAN_TYPE_1;  // CAN总线编号
        uint16_t can_id_base = 1;         // 首个CAN帧ID (后续CAN帧ID依次递增)

        uint32_t last_transmit_time = 0;  // 上次成功发送的时间

    private:
        CAN_Device_t can_devices[FRAME_N]{};  // CAN Tx设备

        TPackedData packed_data{};        // 打包后的数据
        uint8_t frame_buf[FRAME_N][8]{};  // CAN帧发送缓冲区
        uint8_t version_id = 0;           // 当前发送的数据版本ID，每次发送时自增

    public:
        void Init()
        {
            for (size_t frame_i = 0; frame_i < FRAME_N; frame_i++)
            {
                auto& device = can_devices[frame_i];

                device.bus = can_type;
                device.tx_id = can_id_base + frame_i;
                device.rx_id = 0;
                device.rx_callback = nullptr;
                device.offline_callback = nullptr;

                auto errcode = CAN_RegisterDevice(&device);
                assert(errcode != CAN_INVALID_INDEX);
            }
        }

        void Service(uint32_t now_ms)
        {
            // 打包数据
            assert(pack_func != nullptr);
            (*pack_func)(data, packed_data);

            // 数据版本ID自增
            version_id++;

            for (size_t frame_i = 0; frame_i < FRAME_N; frame_i++)
            {
                // 构造并发送数据帧
                frame_buf[frame_i][0] = version_id;

                uint8_t* packed_data_buf = (uint8_t*)&packed_data;
                size_t copy_len = std::min((size_t)7, sizeof(TPackedData) - frame_i * 7);
                std::memcpy(&frame_buf[frame_i][1], &packed_data_buf[frame_i * 7], copy_len);

                // 检查发送是否成功
                bool success = CAN_SendDevice(&can_devices[frame_i], frame_buf[frame_i], 8);
                if (!success)
                {
                    return;
                }
            }

            last_transmit_time = now_ms;
        }
    };

    /**
     * @brief 双板通信接收端
     */
    class Receiver
    {
    public:
        TData data{};  // 接收到的数据

        CanType_e can_type = CAN_TYPE_1;    // CAN总线编号
        uint16_t can_id_base = 1;           // 首个CAN帧ID (后续CAN帧ID依次递增)
        uint32_t watchdog_threshold = 500;  // 看门狗阈值时间 (ms)

        uint32_t last_received_time = 0;
        uint32_t last_can_rx_time = 0;

    private:
        CAN_Device_t can_devices[FRAME_N]{};  // CAN Rx设备

        TPackedData packed_data{};                // 打包后的数据
        uint8_t current_version_id = 0;           // 当前接收的版本ID
        size_t current_version_received_cnt = 0;  // 当前版本接收到的帧数量

    public:
        void Init()
        {
            for (size_t frame_i = 0; frame_i < FRAME_N; frame_i++)
            {
                auto& device = can_devices[frame_i];

                device.bus = can_type;
                device.tx_id = 0;
                device.rx_id = can_id_base + frame_i;
                device.rx_callback = CAN_RxCallback_Wrapper;
                device.offline_callback = nullptr;
                device.device_ptr = this;

                auto errcode = CAN_RegisterDevice(&device);
                assert(errcode != CAN_INVALID_INDEX);
            }
        }

        bool HealthCheck()
        {
            if (HAL_GetTick() - last_received_time > watchdog_threshold)
            {
                if (HAL_GetTick() - last_can_rx_time > watchdog_threshold)
                {
                    elog_warn("BoardLink.R", "BoardLink offline: no CAN Rx.");
                }
                else
                {
                    elog_warn("BoardLink.R", "BoardLink offline: data integrity error.");
                }

                return false;
            }

            return true;
        }

        bool Online() const
        {
            return HAL_GetTick() - last_received_time <= watchdog_threshold;
        }

    private:
        void CAN_RxCallback(const CAN_Frame_t* frame)
        {
            assert(can_id_base <= frame->id && frame->id < can_id_base + FRAME_N);

            last_can_rx_time = HAL_GetTick();

            size_t frame_i = frame->id - can_id_base;  // 帧编号

            // 检查数据版本是否变化
            uint8_t received_version_id = frame->data[0];
            if (received_version_id != current_version_id)
            {
                // 开始接收下一版本
                current_version_id = received_version_id;
                current_version_received_cnt = 0;
            }

            // 拷贝数据
            uint8_t* packed_data_buf = (uint8_t*)&packed_data;
            size_t copy_len = std::min((size_t)7, sizeof(TPackedData) - frame_i * 7);
            std::memcpy(&packed_data_buf[frame_i * 7], &frame->data[1], copy_len);

            current_version_received_cnt++;
            if (current_version_received_cnt == FRAME_N)
            {
                // 当前版本数据接收完成，执行解包
                assert(unpack_func != nullptr);
                (*unpack_func)(packed_data, data);

                last_received_time = HAL_GetTick();
            }
        }

        static void CAN_RxCallback_Wrapper(void* context, const CAN_Frame_t* frame)
        {
            Receiver* receiver = (Receiver*)context;
            receiver->CAN_RxCallback(frame);
        }
    };

    inline static PackFunc* pack_func;      // 数据打包函数
    inline static UnpackFunc* unpack_func;  // 数据解包函数

    BoardLink() = delete;
};

#endif  // defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD)

#endif  // BOARD_LINK_H

#ifndef JUDGE_H
#define JUDGE_H

#include <cstring>
#include <atomic>
#include "Messaging.h"
#include "FreqCounter.h"
#include "Judge_Config.h"
#include "JudgeRoute.h"
#include "Task_Para.h"
#include "elog.h"

template<typename TFrame>
struct JudgeFrame
{
    TFrame data;
    size_t size = sizeof(TFrame);

    JudgeFrame()
    {
    }

    JudgeFrame(const TFrame& data, size_t size = sizeof(TFrame)) : data(data), size(size)
    {
        assert(size <= sizeof(TFrame));
    }
};

/**
 * @brief 裁判系统通信
 */
class Judge
{
public:
#ifdef JUDGE_NORMAL
    JudgeRoute normal{};
#endif

#ifdef JUDGE_TRANSMISSION
    JudgeRoute transmission{};
#endif

public:
    void Init();

    void Service(uint32_t now_ms);

    bool HealthCheck();

    static TaskPara GetTaskPara();

private:
    static void Service_DataCollect();
    static void Collect_ShootData();
    static void Collect_ChassisData();

public:
    static Judge judge;
};

#pragma region Judge Rx Template

template<typename TFrame>
struct _JudgeRx
{
    static_assert(TFrame::FRAME_TYPE == JudgeFrameType::Receive, "Judge: This is a Tx frame, but you are trying to receive it.");

    static inline Output<TFrame> output{};
    static inline Topic<TFrame> topic{};

    static inline Output<JudgeFrame<TFrame>> output_s{};
    static inline Topic<JudgeFrame<TFrame>> topic_s{};

    static inline std::atomic<bool> registered = false;

    static void RxCallback(const uint8_t* data, size_t data_size)
    {
        if (data_size > sizeof(TFrame))
            return;

        JudgeFrame<TFrame> frame;
        std::memcpy(&frame.data, data, data_size);
        frame.size = data_size;

        output_s.write(frame);
        output.write(frame.data);
    }

    static void EnsureRegister()
    {
        if (!registered.exchange(true))
        {
            output_s.bind(topic_s);
            output.bind(topic);

            // 有效期为根据频率计算的周期的两倍 (频率为0则永久有效)
            constexpr float FREQ = TFrame::FRAME_FREQ;
            constexpr uint32_t EXPIRY = FREQ > 1e-3f ? (uint32_t)(1.0f / FREQ * 2.0f * 1000.0f) : UINT32_MAX;
            output_s.setExpiry(EXPIRY);
            output.setExpiry(EXPIRY);

            // 注册到对应链路 (检查对应链路是否可用)
            if constexpr (TFrame::FRAME_ROUTE == JudgeRouteType::Normal)
            {
#ifdef JUDGE_NORMAL
                Judge::judge.normal.Rx_RegisterCallback(TFrame::FRAME_CMD_ID, RxCallback);
#else
                static_assert(false, "Judge: This frame is on NORMAL route, which is not available here.");
#endif
            }
            else if constexpr (TFrame::FRAME_ROUTE == JudgeRouteType::Transmission)
            {
#ifdef JUDGE_TRANSMISSION
                Judge::judge.transmission.Rx_RegisterCallback(TFrame::FRAME_CMD_ID, RxCallback);
#else
                static_assert(false, "Judge: This frame is on TRANSMISSION route, which is not available here.");
#endif
            }
        }
    }
};

/**
 * @brief 接收裁判系统数据 (带帧大小, 适合变长帧类型)
 * @tparam TFrame 帧类型 (judge::*)
 * @return 对应的Topic
 */
template<typename TFrame>
Topic<JudgeFrame<TFrame>>& JudgeRx_WithSize()
{
    using RxFrame = _JudgeRx<TFrame>;
    RxFrame::EnsureRegister();
    return RxFrame::topic_s;
}

/**
 * @brief 接收裁判系统数据 (不带帧大小, 适合定长帧类型)
 * @tparam TFrame 帧类型 (judge::*)
 * @return 对应的Topic
 */
template<typename TFrame>
Topic<TFrame>& JudgeRx()
{
    using RxFrame = _JudgeRx<TFrame>;
    RxFrame::EnsureRegister();
    return RxFrame::topic;
}

#ifdef JUDGE_TRANSMISSION

/**
 * @brief 遥控/键鼠数据 (裁判系统图传链路)
 */
inline Topic<judge::TransmissionRemote> JudgeRx_Remote{};

#endif

#pragma endregion

#pragma region Judge Tx Template

template<typename TFrame>
struct _JudgeTxFrame
{
    static_assert(TFrame::FRAME_TYPE == JudgeFrameType::Send, "Judge: This is a Rx frame, but you are trying to send it.");

    static inline bool has_data = false;
    static inline TFrame data;
    static inline size_t data_size;

    static inline std::atomic<bool> registered = false;

    static std::pair<size_t, const uint8_t*> TxCallback()
    {
        if (has_data)
        {
            has_data = false;
            return {data_size, (const uint8_t*)&data};
        }
        else
        {
            return {0, nullptr};
        }
    }

    static void EnsureRegister()
    {
        if (!registered.exchange(true))
        {
            // 注册到对应链路 (检查对应链路是否可用)
            if constexpr (TFrame::FRAME_ROUTE == JudgeRouteType::Normal)
            {
#ifdef JUDGE_NORMAL
                Judge::judge.normal.Tx_RegisterCallback(TFrame::FRAME_CMD_ID, TxCallback);
#else
                static_assert(false, "Judge: This frame is on NORMAL route, which is not available here.");
#endif
            }
            else if constexpr (TFrame::FRAME_ROUTE == JudgeRouteType::Transmission)
            {
#ifdef JUDGE_TRANSMISSION
                Judge::judge.transmission.Tx_RegisterCallback(TFrame::FRAME_CMD_ID, TxCallback);
#else
                static_assert(false, "Judge: This frame is on TRANSMISSION route, which is not available here.");
#endif
            }
        }
    }

#ifdef JUDGE_WARN_TX_OVERFREQUENCY
    static inline FreqCounter freq_counter{};
    static inline uint32_t last_report_time = UINT32_MAX;

    static void Check_Overfrequency()
    {
        freq_counter.trigger();

        constexpr float FREQ = TFrame::FRAME_FREQ;
        if constexpr (FREQ > 1e-3f)
        {
            if (freq_counter.frequency() >= FREQ * JUDGE_TX_OVERFREQUENCY_THRESHOLD)
            {
                uint32_t current_time = osKernelGetTickCount();
                if (last_report_time == UINT32_MAX || current_time - last_report_time >= 1000)
                {
                    elog_warn("Judge", "Tx frame 0x%04x overfrequency: %.2fHz(now) / %.2fHz(limit)", (int)TFrame::FRAME_CMD_ID, freq_counter.frequency(), FREQ);
                    last_report_time = current_time;
                }
            }
        }
    }
#endif
};

/**
 * @brief 发送裁判系统数据帧
 * @tparam TFrame 数据帧类型
 * @param data 数据
 * @param data_size 数据大小
 */
template<typename TFrame>
void JudgeTx_Send(const TFrame& data, size_t data_size = sizeof(TFrame))
{
    using TxFrame = _JudgeTxFrame<TFrame>;

    TxFrame::EnsureRegister();
#ifdef JUDGE_WARN_TX_OVERFREQUENCY
    TxFrame::Check_Overfrequency();
#endif

    TASK_CRITICAL
    {
        std::memcpy(TxFrame::data, &data);
        TxFrame::data_size = data_size;
    }
}

#pragma endregion

namespace judge_data
{
#ifdef JUDGE_NORMAL
    extern Output<Shoot_JudgeData> shoot;      // 裁判系统 发射相关数据
    extern Output<Chassis_JudgeData> chassis;  // 裁判系统 底盘相关数据
#endif
}  // namespace judge_data

#endif  // JUDGE_H

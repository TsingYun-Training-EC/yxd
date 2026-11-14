#ifndef CAN_BUS_POLICY_H
#define CAN_BUS_POLICY_H

#include <cstdint>
#include "CAN_Config.h"

/** @brief 不依赖 HAL 的配置/长度校验，供底层与主机验证共用。 */
namespace can_policy
{
    struct Timing
    {
        uint32_t prescaler, seg1, seg2, sjw;
    };
    struct Tdc
    {
        uint32_t offset, filter;
    };
    struct Config
    {
        uint32_t profile, capacity;
        Timing nominal, data;
        Tdc tdc;
    };
    constexpr bool LegalLength(uint32_t bytes)
    {
        return bytes <= 8 || bytes == 12 || bytes == 16 || bytes == 20 || bytes == 24 ||
               bytes == 32 || bytes == 48 || bytes == 64;
    }
    constexpr bool ValidTiming(Timing t, bool data)
    {
        return t.prescaler >= 1 && t.prescaler <= (data ? 32U : 512U) &&
               t.seg1 >= 1 && t.seg1 <= (data ? 32U : 256U) &&
               t.seg2 >= 1 && t.seg2 <= (data ? 16U : 128U) &&
               t.sjw >= 1 && t.sjw <= t.seg2;
    }
    constexpr bool ValidConfig(Config c)
    {
        return c.profile <= CAN_PROFILE_FD_BOARDLINK && c.capacity >= 8 && LegalLength(c.capacity) &&
               ValidTiming(c.nominal, false) && ValidTiming(c.data, true) &&
               c.tdc.offset <= 127 && c.tdc.filter <= 127;
    }
    constexpr Config CONFIGS[] = {
        {CAN_BUS1_PROFILE, CAN_BUS1_MAX_PAYLOAD, CAN_BUS1_NOMINAL_TIMING, CAN_BUS1_DATA_TIMING, CAN_BUS1_TDC},
        {CAN_BUS2_PROFILE, CAN_BUS2_MAX_PAYLOAD, CAN_BUS2_NOMINAL_TIMING, CAN_BUS2_DATA_TIMING, CAN_BUS2_TDC},
        {CAN_BUS3_PROFILE, CAN_BUS3_MAX_PAYLOAD, CAN_BUS3_NOMINAL_TIMING, CAN_BUS3_DATA_TIMING, CAN_BUS3_TDC}
    };
    static_assert(ValidConfig(CONFIGS[0]) && ValidConfig(CONFIGS[1]) && ValidConfig(CONFIGS[2]), "Invalid CAN configuration");
    static_assert(CAN_KERNEL_CLOCK_HZ > 0, "Invalid CAN clock");
    constexpr uint8_t Capacity(Config c)
    {
        return c.profile == CAN_PROFILE_FD_BOARDLINK ? c.capacity : 8U;
    }
    // 当前 STM32H7 HAL 的元素尺寸常量恰好是包含两个头字的 word 数。
    constexpr uint32_t ElementWords(uint32_t bytes)
    {
        return 2U + bytes / 4U;
    }
    constexpr uint64_t RamWords(uint32_t std_filters, uint32_t ext_filters, uint32_t fifo0, uint32_t fifo1, uint32_t rx_buffers, uint32_t tx_events, uint32_t tx_buffers, uint32_t tx_fifo, uint32_t rx_words, uint32_t tx_words)
    {
        return uint64_t(std_filters) + uint64_t(ext_filters) * 2U +
               (uint64_t(fifo0) + fifo1 + rx_buffers) * rx_words + uint64_t(tx_events) * 2U +
               (uint64_t(tx_buffers) + tx_fifo) * tx_words;
    }
}  // namespace can_policy

#endif  // CAN_BUS_POLICY_H

#ifndef FREQ_COUNTER_H
#define FREQ_COUNTER_H

#include <cstdint>
#include "cmsis_os2.h"
#include "IRQ.h"

/**
 * @brief 频率统计算法 (自适应一阶滤波)
 */
class FreqCounter
{
public:
    /**
     * @brief 滤波时间常数
     * @details 越大越平滑，响应越慢
     * @details 默认参数的阶跃响应大约在1s左右
     */
    float filter_tau = 0.1f;

private:
    uint32_t event_cnt = 0;
    uint32_t last_tick = 0;
    uint32_t last_cnt = 0;
    float filtered_freq = 0.0f;

public:
    FreqCounter()
    {
    }

    /**
     * @brief 触发事件计数
     * @param n 次数
     */
    void trigger(uint32_t n = 1)
    {
        TASK_CRITICAL
        {
            event_cnt += n;
            update();
        }
    }

    /**
     * @brief 获取当前滤波后的频率
     * @return 频率 (Hz)
     */
    float frequency()
    {
        TASK_CRITICAL
        {
            update();
            return filtered_freq;
        }
    }

    /**
     * @brief 获取总次数
     * @return 总次数
     */
    uint32_t total_count() const
    {
        TASK_CRITICAL
        {
            return event_cnt;
        }
    }

private:
    void update()
    {
        uint32_t now_tick = osKernelGetTickCount();

        if (now_tick != last_tick)
        {
            uint32_t dt_ms = now_tick - last_tick;
            uint32_t dc = event_cnt - last_cnt;

            float freq_raw = (float)dc / (dt_ms * 0.001f);

            float dt_sec = dt_ms * 0.001f;
            float alpha = dt_sec / (filter_tau + dt_sec);
            filtered_freq = alpha * freq_raw + (1.0f - alpha) * filtered_freq;

            last_tick = now_tick;
            last_cnt = event_cnt;
        }
    }
};

#endif  // FREQ_COUNTER_H

#ifndef SG_FILTER_H
#define SG_FILTER_H

#include <cstdint>

/**
 * @brief 二阶 Savitzky-Golay 滤波器
 * @details 输出平滑后的原函数值和微分值
 * @tparam M 窗口长度 (实际数据点数量为2M+1)
 */
template<uint32_t M>
class SG_Filter
{
public:
    float dt = 1e-3f;  // 时间片长度 (s)

private:
    uint32_t history_i = 0;
    uint32_t cycles = 0;
    float history[2 * M + 1]{};
    float value_result{};
    float derivative_result{};

public:
    /**
     * @brief 重置
     */
    void reset()
    {
        cycles = history_i = 0;
    }

    /**
     * @brief 更新一帧计算
     * @param new_y 传入的新数值
     */
    void update(float new_y)
    {
        history[history_i++] = new_y;
        history_i %= 2 * M + 1;

        cycles++;
        if (cycles < 2 * M + 1)
            return;

        float y_sum = 0.0f, dy_sum = 0.0f;
        for (int i = -(int)M; i <= (int)M; i++)
        {
            float y = history[(history_i + i + M) % (2 * M + 1)];

            constexpr float y_sum_common = 3 * M * M + 3 * M - 1;
            y_sum += (y_sum_common - 5 * i * i) * y;

            dy_sum += i * y;
        }

        constexpr float y_denom = (2 * M + 3) * (2 * M + 1) * (2 * M - 1) / 3.0f;
        value_result = y_sum / y_denom;

        constexpr float dy_denom = M * (M + 1) * (2 * M + 1) / 3.0f;
        derivative_result = dy_sum / dy_denom / dt;
    }

    bool is_ready() const
    {
        return cycles >= 2 * M + 1;
    }

    /**
     * @brief 平滑后的y值
     */
    float y_filtered() const
    {
        if (is_ready())
            return value_result;
        else if (cycles > 0)
            return history[history_i - 1];
        else
            return 0.0f;
    }

    /**
     * @brief 平滑后的dy/dt微分值
     */
    float dy_dt_filtered() const
    {
        return is_ready() ? derivative_result : 0.0f;
    }
};

#endif  // SG_FILTER_H

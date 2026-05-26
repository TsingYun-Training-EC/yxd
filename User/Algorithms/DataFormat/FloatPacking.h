#ifndef FLOAT_PACKING_H
#define FLOAT_PACKING_H

#include <cstdint>

constexpr uint32_t PackFloat(float value, float l_bound, float r_bound, uint32_t bits_n)
{
    uint32_t packed_max = ((uint32_t)1 << bits_n) - (uint32_t)1;

    if (value <= l_bound)
        return 0;
    if (value >= r_bound)
        return packed_max;

    float k = (value - l_bound) / (r_bound - l_bound);
    return k * packed_max;
}

constexpr float UnpackFloat(uint32_t packed_value, float l_bound, float r_bound, uint32_t bits_n)
{
    uint32_t packed_max = ((uint32_t)1 << bits_n) - (uint32_t)1;
    float k = (float)packed_value / (float)packed_max;
    return k * r_bound + (1.0f - k) * l_bound;
}

/**
 * @brief 创建浮点数打包配置
 * @details 后续请使用Pack_XXX()和Unpack_XXX()函数打包/解包浮点数值
 * @param NAME 配置名称
 * @param L_BOUND 数值下界
 * @param R_BOUND 数值上界
 * @param BITS_N 打包位宽
 */
#define FLOAT_PACKING_CONFIG(NAME, L_BOUND, R_BOUND, BITS_N)              \
    static_assert(0 < (BITS_N) && (BITS_N) <= 32, "");                    \
    constexpr uint32_t Pack_##NAME(float value)                           \
    {                                                                     \
        return PackFloat(value, (L_BOUND), (R_BOUND), (BITS_N));          \
    }                                                                     \
    constexpr float Unpack_##NAME(uint32_t packed_value)                  \
    {                                                                     \
        return UnpackFloat(packed_value, (L_BOUND), (R_BOUND), (BITS_N)); \
    }

#endif  // FLOAT_PACKING_H

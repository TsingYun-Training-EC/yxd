#ifndef DRV_MATH_H
#define DRV_MATH_H

#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdint.h>

/**
 * @file    Driver_math.h
 * @brief   通用数学工具头文件。
 * @details
 *          本文件用于提供嵌入式控制中常用的基础数学工具。
 *          这些函数和模板应尽量保持“纯工具”属性，不依赖业务层和硬件层。
 */

#define PI       (3.14159265358979323846f) /**< 圆周率 */
#define DEG2RAD  (PI / 180.0f)             /**< 角度转弧度系数 */
#define RAD2DEG  (180.0f / PI)             /**< 弧度转角度系数 */

/**
 * @brief 原地进行 16 位大小端转换。
 * @param Address 待转换数据的地址。
 */
void Math_Endian_Reverse_16(void *Address);

/**
 * @brief 进行 16 位大小端转换，并写入目标地址。
 * @param Source 源数据地址。
 * @param Destination 目标数据地址。
 */
void Math_Endian_Reverse_16(void *Source, void *Destination);

/**
 * @brief 原地进行 32 位大小端转换。
 * @param Address 待转换数据的地址。
 */
void Math_Endian_Reverse_32(void *Address);

/**
 * @brief 进行 32 位大小端转换，并写入目标地址。
 * @param Source 源数据地址。
 * @param Destination 目标数据地址。
 */
void Math_Endian_Reverse_32(void *Source, void *Destination);

/**
 * @brief 计算 8 位数组求和。
 * @param Address 数组首地址。
 * @param Length 数组元素数量。
 * @return 累加结果。
 */
uint8_t Math_Sum_8(uint8_t *Address, uint32_t Length);

/**
 * @brief 计算 16 位数组求和。
 * @param Address 数组首地址。
 * @param Length 数组元素数量。
 * @return 累加结果。
 */
uint16_t Math_Sum_16(uint16_t *Address, uint32_t Length);

/**
 * @brief 计算 32 位数组求和。
 * @param Address 数组首地址。
 * @param Length 数组元素数量。
 * @return 累加结果。
 */
uint32_t Math_Sum_32(uint32_t *Address, uint32_t Length);

/**
 * @brief 计算 sinc 函数。
 * @param x 输入值。
 * @return sinc(x) 的结果。
 * @note 当 x 接近 0 时按极限处理，返回 1。
 */
float Math_Sinc(float x);

/**
 * @brief 将角度规范到 [-180, 180)。
 * @param angle_deg 输入角度，单位：deg。
 * @return 规范化后的角度。
 */
float Math_Wrap_Angle_Deg(float angle_deg);

/**
 * @brief 将角度规范到 [0, 360)。
 * @param angle_deg 输入角度，单位：deg。
 * @return 规范化后的角度。
 */
float Math_Wrap_Angle_Deg_360(float angle_deg);

/**
 * @brief 将弧度规范到 [-PI, PI)。
 * @param angle_rad 输入弧度，单位：rad。
 * @return 规范化后的弧度。
 */
float Math_Wrap_Angle_Rad(float angle_rad);

/**
 * @brief 将弧度规范到 [0, 2PI)。
 * @param angle_rad 输入弧度，单位：rad。
 * @return 规范化后的弧度。
 */
float Math_Wrap_Angle_Rad_360(float angle_rad);

/**
 * @brief 计算两个角度之间的最短差值。
 * @param target_deg 目标角度，单位：deg。
 * @param now_deg 当前角度，单位：deg。
 * @return 从当前角度到目标角度的最短角度差，范围为 [-180, 180)。
 */
float Math_Angle_Diff_Deg(float target_deg, float now_deg);

/**
 * @brief 角度转弧度。
 * @param angle_deg 角度值，单位：deg。
 * @return 对应弧度值，单位：rad。
 */
float Math_Deg_To_Rad(float angle_deg);

/**
 * @brief 弧度转角度。
 * @param angle_rad 弧度值，单位：rad。
 * @return 对应角度值，单位：deg。
 */
float Math_Rad_To_Deg(float angle_rad);

/** Convert rpm to rad/s. */
float Math_Rpm_To_Rad_S(float rpm);

/** Convert motor-side rpm to output-side rad/s with a positive reduction rate. */
float Math_Rpm_To_Reduced_Rad_S(float rpm, float reduction_rate);

/** Round value upward to the nearest positive step multiple. */
float Math_Ceil_To_Step(float value, float step);

/**
 * @brief 对输入值进行限幅。
 * @tparam Type 数值类型。
 * @param x 待限幅变量地址。
 * @param Min 最小值。
 * @param Max 最大值。
 */
template <typename Type>
void Math_Constrain(Type *x, Type Min, Type Max)
{
    if (*x < Min)
    {
        *x = Min;
    }
    else if (*x > Max)
    {
        *x = Max;
    }
}

/**
 * @brief 返回限幅后的值。
 * @tparam Type 数值类型。
 * @param x 输入值。
 * @param Min 最小值。
 * @param Max 最大值。
 * @return 限幅后的结果。
 */
template <typename Type>
Type Math_Constrain(Type x, Type Min, Type Max)
{
    Math_Constrain(&x, Min, Max);
    return x;
}

/**
 * @brief 求绝对值。
 * @tparam Type 数值类型。
 * @param x 输入值。
 * @return x 的绝对值。
 */
template <typename Type>
Type Math_Abs(Type x)
{
    return ((x > static_cast<Type>(0)) ? x : -x);
}

/**
 * @brief 求符号。
 * @tparam Type 数值类型。
 * @param x 输入值。
 * @return 大于 0 返回 1，小于 0 返回 -1，等于 0 返回 0。
 */
template <typename Type>
int Math_Sign(Type x)
{
    return (static_cast<Type>(0) < x) - (x < static_cast<Type>(0));
}

/**
 * @brief 求平方。
 * @tparam Type 数值类型。
 * @param x 输入值。
 * @return x 的平方。
 */
template <typename Type>
Type Math_Square(Type x)
{
    return x * x;
}

/**
 * @brief 对输入值应用死区。
 * @tparam Type 数值类型。
 * @param x 输入值。
 * @param deadband 死区大小。
 * @return 若绝对值小于死区则返回 0，否则返回原值。
 */
template <typename Type>
Type Math_Apply_Deadband(Type x, Type deadband)
{
    return (Math_Abs(x) < deadband) ? static_cast<Type>(0) : x;
}

/**
 * @brief 线性插值。
 * @tparam Type 数值类型。
 * @param a 起点值。
 * @param b 终点值。
 * @param t 插值系数，通常范围为 [0, 1]。
 * @return 插值结果。
 */
template <typename Type>
Type Math_Lerp(Type a, Type b, Type t)
{
    return a + (b - a) * t;
}

/**
 * @brief 限制单次变化量。
 * @tparam Type 数值类型。
 * @param current 当前值。
 * @param target 目标值。
 * @param step_max 单次允许的最大变化量，需为正数。
 * @return 限制变化后的结果。
 */
template <typename Type>
Type Math_Limit_Step(Type current, Type target, Type step_max)
{
    if (step_max <= static_cast<Type>(0))
    {
        return current;
    }

    const Type delta = target - current;
    if (delta > step_max)
    {
        return current + step_max;
    }
    if (delta < -step_max)
    {
        return current - step_max;
    }
    return target;
}

/**
 * @brief Smoothstep 平滑化函数
 * @param x 输入 [0, 1]
 * @return 平滑化后的结果
 */
float Math_Smoothstep(float x);

#endif // DRV_MATH_H

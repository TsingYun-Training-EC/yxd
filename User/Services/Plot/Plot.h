#ifndef PLOT_H
#define PLOT_H

#include <cstddef>
#include <initializer_list>

/**
 * @brief 设置绘图数据 (单个通道)
 * @param module_name 模块名称
 * @param channel 通道ID (0~15)
 * @param value 数值
 */
void Plot_SetChannel(const char* module_name, size_t channel, float value);

/**
 * @brief 设置绘图数据 (一次性设置所有通道)
 * @param module_name 模块名称
 * @param values 数值
 */
void Plot_Set(const char* module_name, std::initializer_list<float> values);

/**
 * @brief 初始化绘图
 */
void Plot_Init();

#endif  // PLOT_H

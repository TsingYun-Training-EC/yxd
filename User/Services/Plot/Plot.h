#ifndef PLOT_H
#define PLOT_H

#include "Plot_Config.h"

#include <cstddef>
#include <initializer_list>

/**
 * @brief 设置绘图数据 (单个通道)
 * @param module_name 模块名称
 * @param channel_index 通道ID (0~15)
 * @param value 数值
 * @param description 数值描述 (可选, 只允许字母/数字/下划线/空格)
 */
void Plot_SetChannel(const char* module_name, size_t channel_index, float value, const char* description = nullptr);

/**
 * @brief 设置绘图数据 (一次性设置所有通道)
 * @param module_name 模块名称
 * @param values 数值
 * @param descriptions 各通道数值描述 (可选, 只允许字母/数字/下划线/空格)
 */
void Plot_Set(const char* module_name, std::initializer_list<float> values, std::initializer_list<const char*> descriptions = {});

/**
 * @brief 初始化绘图
 */
void Plot_Init();

void Plot_Service(uint32_t);

struct Plot_ModuleData
{
    bool enabled = false;
    char module_name[16]{};
    size_t channel_n = 0;
    float values[PLOT_CHANNELS_MAX_N]{};
    const char* descriptions[PLOT_CHANNELS_MAX_N]{};
};

#endif  // PLOT_H

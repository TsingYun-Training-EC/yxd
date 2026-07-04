#ifndef PLOT_CONFIG_H
#define PLOT_CONFIG_H

#include <cstddef>
#include <cstdint>

/*
 * 绘图总开关
 */
#define ENABLE_PLOT

/*
 * 绘图模块选择
 * 在这里填写需要绘图的模块名
 */
inline const char* PLOT_MODULE_NAME = "MyModule";

/*
 * 上位机软件选择
 */
#define PLOT_USE_VOFA         // 使用Vofa上位机
// #define PLOT_USE_SERIAL_PLOT  // 使用SerialPlot上位机

/*
 * 通信方式选择
 */
// #define PLOT_USE_RTT                  // 使用RTT与上位机通信 (SerialPlot不支持)
#define PLOT_USE_UART                 // 使用UART与上位机通信
constexpr uint32_t PLOT_UART_ID = 1;  // 绘图UART端口号

constexpr size_t PLOT_CHANNELS_MAX_N = 16;  // 通道数量上限

#endif  // PLOT_CONFIG_H

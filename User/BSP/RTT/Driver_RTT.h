#ifndef DRIVER_RTT_H
#define DRIVER_RTT_H

#include <cstddef>
#include <cstdint>

void RTT_Init();  // 初始化RTT通信

void RTT_Flush();  // 清空RTT缓冲区，输出全部数据

constexpr int RTT_BUFFER_INDEX = 0;        // RTT通道0: 日志 (文本)
constexpr int RTT_PLOT_BUFFER_INDEX = 1;  // RTT通道1: 绘图数据 (二进制)

constexpr size_t RTT_BUFFER_SIZE = 4096;       // 日志通道缓冲区大小
constexpr size_t RTT_PLOT_BUFFER_SIZE = 2048;  // 绘图通道缓冲区大小

extern uint8_t RTT_buffer[RTT_BUFFER_SIZE];            // RTT日志缓冲区 (通道0)
extern uint8_t RTT_plot_buffer[RTT_PLOT_BUFFER_SIZE];  // RTT绘图缓冲区 (通道1)

extern bool RTT_Initialized;

constexpr uint32_t RTT_OUT_TERMINAL = 1;

#endif  // DRIVER_RTT_H

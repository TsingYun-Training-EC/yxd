#ifndef DRIVER_RTT_H
#define DRIVER_RTT_H

#include <cstddef>
#include <cstdint>

void RTT_Init();  // 初始化RTT通信

void RTT_Flush();  // 清空RTT缓冲区，输出全部数据

constexpr int RTT_BUFFER_INDEX = 0;  // 使用的RTT缓冲编号

constexpr size_t RTT_BUFFER_SIZE = 1024;  // RTT缓冲区大小

extern uint8_t RTT_buffer[RTT_BUFFER_SIZE];  // RTT缓冲区

#endif  // DRIVER_RTT_H

#include "Driver_RTT.h"

#include "SEGGER_RTT.h"

void RTT_Init()
{
    // 初始化RTT
    SEGGER_RTT_Init();

    // 初始化上传缓冲区
    // 工作模式: 非阻塞写入队列，当队列满时多余数据被丢弃
    // 通道0: 日志 (文本)
    SEGGER_RTT_ConfigUpBuffer(RTT_BUFFER_INDEX, nullptr, RTT_buffer, sizeof(RTT_buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);
    // 通道1: 绘图数据 (二进制)
    SEGGER_RTT_ConfigUpBuffer(RTT_PLOT_BUFFER_INDEX, "Plot", RTT_plot_buffer, sizeof(RTT_plot_buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);

    // SEGGER_RTT_TerminalOut(RTT_OUT_TERMINAL, RTT_CTRL_CLEAR RTT_CTRL_RESET);
    // SEGGER_RTT_TerminalOut(RTT_OUT_TERMINAL, RTT_CTRL_TEXT_BRIGHT_GREEN "RTT Test!\r\n");
    // SEGGER_RTT_TerminalOut(RTT_OUT_TERMINAL, RTT_CTRL_RESET);

    RTT_Initialized = true;
}

void RTT_Flush()
{
    if (!RTT_Initialized)
    {
        return;
    }

    // 刷新上行缓冲区，等待调试器读取完毕
    while (SEGGER_RTT_HasDataUp(RTT_BUFFER_INDEX) != 0)
    {
    }

    // 刷新绘图通道
    while (SEGGER_RTT_HasDataUp(RTT_PLOT_BUFFER_INDEX) != 0)
    {
    }
}

uint8_t RTT_buffer[RTT_BUFFER_SIZE];
uint8_t RTT_plot_buffer[RTT_PLOT_BUFFER_SIZE];

bool RTT_Initialized = false;

SEGGER_RTT_CB _SEGGER_RTT __attribute__((section(".rtt_section"), used));

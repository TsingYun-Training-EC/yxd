#include "Driver_RTT.h"

#include "SEGGER_RTT.h"

void RTT_Init()
{
    // 初始化RTT
    SEGGER_RTT_Init();

    // 初始化上传缓冲区
    // 工作模式: 非阻塞写入队列，当队列满时多余数据被丢弃
    SEGGER_RTT_ConfigUpBuffer(RTT_BUFFER_INDEX, nullptr, RTT_buffer, sizeof(RTT_buffer), SEGGER_RTT_MODE_NO_BLOCK_SKIP);

    // SEGGER_RTT_TerminalOut(1, RTT_CTRL_CLEAR RTT_CTRL_RESET);
    // SEGGER_RTT_TerminalOut(1, RTT_CTRL_TEXT_BRIGHT_GREEN "RTT Test!\r\n");
    SEGGER_RTT_TerminalOut(1, RTT_CTRL_CLEAR RTT_CTRL_RESET);
}

void RTT_Flush()
{
    while (SEGGER_RTT_HasData(RTT_BUFFER_INDEX) != 0)
    {
    }
}

uint8_t RTT_buffer[RTT_BUFFER_SIZE];

SEGGER_RTT_CB _SEGGER_RTT __attribute__((section(".rtt_section"), used));

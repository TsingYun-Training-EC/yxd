#include "DebugCmd.h"

#include "Debug_Config.h"
#include "Plot_Config.h"
#include "TaskManager.h"
#include "UartReceiver.h"

#ifdef ENABLE_DEBUG_COMMAND

#if defined(ENABLE_PLOT) && defined(PLOT_USE_RTT)
#define USE_RTT_RECEIVER_1
#endif

#ifdef USE_RTT_RECEIVER_1
static char s_rtt_receiver_buf_1[DEBUG_CMD_BUF_SIZE];
#endif

#if defined(ENABLE_PLOT) && defined(PLOT_USE_UART)
#define USE_UART_RECEIVER
#endif
#define USE_UART_RECEIVER  // TODO

#ifdef USE_UART_RECEIVER
static UartReceiver s_uart_receiver;
#endif

void DebugCmd_InitReceivers()
{
#ifdef ENABLE_DEBUG_COMMAND

#ifdef USE_RTT_RECEIVER_1
    SEGGER_RTT_ConfigDownBuffer(1, nullptr, s_rtt_receiver_buf_1, DEBUG_CMD_BUF_SIZE, SEGGER_RTT_MODE_NO_BLOCK_SKIP);
#endif

#ifdef USE_UART_RECEIVER
    s_uart_receiver.Init(PLOT_UART_ID, DEBUG_CMD_BUF_SIZE, true, 1000);
#endif

#endif
}

void DebugCmd_HandleReceivers(uint32_t)
{
    static char s_rtt_temp_buffer[DEBUG_CMD_BUF_SIZE];

    if (size_t rx_length = SEGGER_RTT_ReadNoLock(0, s_rtt_temp_buffer, DEBUG_CMD_BUF_SIZE))
        DebugCmd_OnTextReceived(s_rtt_temp_buffer, rx_length);

#ifdef USE_RTT_RECEIVER_1
    if (size_t rx_length = SEGGER_RTT_ReadNoLock(1, s_rtt_temp_buffer, DEBUG_CMD_BUF_SIZE))
        DebugCmd_OnTextReceived(s_rtt_temp_buffer, rx_length);
#endif

#ifdef USE_UART_RECEIVER
    s_uart_receiver.Handle();
    if (s_uart_receiver.Available())
    {
        DebugCmd_OnTextReceived((char*)s_uart_receiver.Data(), s_uart_receiver.Available());
        s_uart_receiver.ConsumeData();
    }
#endif
}

#else

void DebugCmd_InitReceivers()
{
}

void DebugCmd_HandleReceivers()
{
}

#endif

#include "Plot.h"

#include <cstring>
#include <cassert>
#include <algorithm>
#include "Plot_Config.h"
#include "UartSender.h"
#include "TaskManager.h"
#include "elog.h"
#include "SEGGER_RTT.h"
#include "Driver_RTT.h"

#ifdef ENABLE_PLOT

#if !(defined(PLOT_USE_VOFA) ^ defined(PLOT_USE_SERIAL_PLOT))
#error "Please select a plot software"
#error "See Plot_Config.h"
#endif

#if !(defined(PLOT_USE_UART) ^ defined(PLOT_USE_RTT))
#error "Please select a plot method"
#error "See Plot_Config.h"
#endif

#if defined(PLOT_USE_RTT) && defined(PLOT_USE_SERIAL_PLOT)
#error "SerialPlot does not support RTT communication"
#error "See Plot_Config.h"
#endif

#endif

float plot_channels[PLOT_CHANNELS_MAX_N]{};

size_t plot_channel_n = 0;

uint8_t plot_data[128]{};
size_t plot_data_size = 0;

#ifdef PLOT_USE_UART
UartSender plot_uart_sender{};
#endif

void Plot_SetChannel(const char* module_name, size_t channel, float value)
{
    if (std::strcmp(module_name, PLOT_MODULE_NAME) != 0)
        return;

    assert(channel < PLOT_CHANNELS_MAX_N);
    plot_channel_n = std::max(channel, plot_channel_n);

    plot_channels[channel] = value;
}

void Plot_Set(const char* module_name, std::initializer_list<float> values)
{
    if (std::strcmp(module_name, PLOT_MODULE_NAME) != 0)
        return;

    assert(values.size() < PLOT_CHANNELS_MAX_N);
    plot_channel_n = std::max(values.size(), plot_channel_n);

    int i = 0;
    for (auto value : values)
        plot_channels[i++] = value;
}

#define PLOT_DATA_PUSH(data, size)                           \
    std::memcpy(&plot_data[plot_data_size], (data), (size)); \
    plot_data_size += (size);

void Plot_MakeFrame_SerialPlot()
{
    plot_data_size = 0;

    uint8_t FRAME_HEADER[] = {0xAB, (uint8_t)(plot_channel_n * sizeof(float))};
    PLOT_DATA_PUSH(FRAME_HEADER, sizeof(FRAME_HEADER));

    PLOT_DATA_PUSH(plot_channels, plot_channel_n * sizeof(float));
}

void Plot_MakeFrame_Vofa()
{
    plot_data_size = 0;

    PLOT_DATA_PUSH(plot_channels, plot_channel_n * sizeof(float));

    constexpr uint8_t FRAME_TAIL[] = {0x00, 0x00, 0x80, 0x7F};
    PLOT_DATA_PUSH(FRAME_TAIL, sizeof(FRAME_TAIL));
}

#undef PLOT_DATA_PUSH

void Plot_Transmit_UART()
{
#ifdef PLOT_USE_UART
    plot_uart_sender.WriteData(plot_data, plot_data_size);
    plot_uart_sender.Handle();
#endif
}

void Plot_Transmit_RTT()
{
    if (SEGGER_RTT_GetAvailWriteSpace(RTT_BUFFER_INDEX))
    {
        SEGGER_RTT_SetTerminal(RTT_OUT_TERMINAL);
        SEGGER_RTT_WriteSkipNoLock(RTT_BUFFER_INDEX, plot_data, plot_data_size);
    }
}

void Plot_Service(uint32_t now_ms)
{
    if (plot_channel_n == 0)
    {
        if (now_ms % 5000 == 0 && now_ms > 0)
            elog_warn("Plot", "Plot is enabled for module \"%s\", but no data is received", PLOT_MODULE_NAME);

        return;
    }

#ifdef PLOT_USE_SERIAL_PLOT
    Plot_MakeFrame_SerialPlot();
#elifdef PLOT_USE_VOFA
    Plot_MakeFrame_Vofa();
#endif

#ifdef PLOT_USE_UART
    Plot_Transmit_UART();
#elifdef PLOT_USE_RTT
    Plot_Transmit_RTT();
#endif
}

void Plot_Init()
{
    static bool initialized = false;
    assert(!initialized);
    initialized = true;

#ifdef ENABLE_PLOT

#ifdef PLOT_USE_UART
    plot_uart_sender.Init(PLOT_UART_ID, 128, 0);
#endif

    constexpr TaskPara PLOT_TASK_PARA = {
        .period_ms = 1,
        .stack_words = 1024,
        .priority = kPriorityService
    };
    AddTask(Plot_Service, "PlotTask", PLOT_TASK_PARA);

    elog_info("Plot", "Plot enabled for module: %s", PLOT_MODULE_NAME);

#ifdef PLOT_USE_SERIAL_PLOT
    elog_info("Plot", "Plot software: SerialPlot");
#elifdef PLOT_USE_VOFA
    elog_info("Plot", "Plot software: VOFA");
#endif

#ifdef PLOT_USE_UART
    elog_info("Plot", "Plot type: UART");
#elifdef PLOT_USE_RTT
    elog_info("Plot", "Plot type: RTT");
#endif

#else

    elog_info("Plot", "Plot disabled");

#endif
}

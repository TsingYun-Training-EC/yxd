#include "Plot.h"

#include <cstring>
#include <cassert>
#include <optional>
#include "Plot_Config.h"
#include "UartSender.h"
#include "elog.h"
#include "SEGGER_RTT.h"
#include "Driver_RTT.h"
#include "IRQ.h"
#include "DebugCmd.h"
#include "Debug_Config.h"

#pragma region Plot Core Logic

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

static Plot_ModuleData plot_modules[PLOT_MODULES_MAX_N];

static size_t plot_channel_n = 0;
static float plot_channels[PLOT_MODULES_MAX_N * PLOT_CHANNELS_MAX_N];

static uint8_t plot_data[128]{};
static size_t plot_data_size = 0;

#ifdef PLOT_USE_UART
static UartSender plot_uart_sender{};
#endif

static Plot_ModuleData* Plot_FindModule(const char* module_name)
{
    for (uint32_t i = 0; i < PLOT_MODULES_MAX_N; i++)
    {
        if (plot_modules[i].enabled && std::strcmp(plot_modules[i].module_name, module_name) == 0)
        {
            return &plot_modules[i];
        }
    }

    return nullptr;
}

void Plot_SetChannel(const char* module_name, size_t channel_index, float value, const char* description)
{
#ifdef ENABLE_PLOT

    assert(channel_index < PLOT_CHANNELS_MAX_N);

    auto* module_data = Plot_FindModule(module_name);
    if (module_data == nullptr)
        return;

    TASK_CRITICAL
    {
        module_data->channel_n = std::max(channel_index + 1, module_data->channel_n);
        module_data->values[channel_index] = value;
        module_data->descriptions[channel_index] = description;
    }

#endif
}

void Plot_Set(const char* module_name, std::initializer_list<float> values, std::initializer_list<const char*> descriptions)
{
#ifdef ENABLE_PLOT

    assert(values.size() < PLOT_CHANNELS_MAX_N);
    assert(descriptions.size() == 0 || descriptions.size() == values.size());

    auto* module_data = Plot_FindModule(module_name);
    if (module_data == nullptr)
        return;

    TASK_CRITICAL
    {
        module_data->channel_n = values.size();
        std::memcpy(module_data->values, std::data(values), values.size() * sizeof(float));
        if (descriptions.size() != 0)
            std::memcpy(module_data->descriptions, std::data(descriptions), values.size() * sizeof(const char*));
        else
            std::memset(module_data->descriptions, 0, values.size() * sizeof(const char*));
    }

#endif
}

static void Plot_CollectValues()
{
    plot_channel_n = 0;
    TASK_CRITICAL
    {
        for (uint32_t module_i = 0; module_i < PLOT_MODULES_MAX_N; module_i++)
        {
            auto& module = plot_modules[module_i];
            if (module.enabled)
            {
                std::memcpy(&plot_channels[plot_channel_n], module.values, module.channel_n * sizeof(float));
                plot_channel_n += module.channel_n;
            }
        }
    }
}

static void Plot_ResetModules()
{
    TASK_CRITICAL
    {
        for (uint32_t module_i = 0; module_i < PLOT_MODULES_MAX_N; module_i++)
        {
            plot_modules[module_i] = {.enabled = false};
        }
    }
}

static void Plot_CheckAvailability(bool report_as_command_feedback = false)
{
    static char s_plot_names_buf[72];

    s_plot_names_buf[0] = 0;
    bool flag = false, first = true;
    for (uint32_t i = 0; i < PLOT_MODULES_MAX_N; i++)
    {
        auto& module = plot_modules[i];
        if (!module.enabled)
            continue;

        if (module.channel_n == 0)
        {
            if (!first)
                std::strcat(s_plot_names_buf, ", ");
            else
                first = false;

            std::strcat(s_plot_names_buf, module.module_name);

            flag = true;
        }
    }

    if (flag)
    {
        if (report_as_command_feedback)
            DebugCmd_Feedback(CMD_FEEDBACK_WARN, "Data unavailable from module(s): %s", s_plot_names_buf);
        else
            elog_warn("Plot", "Data unavailable from module(s): %s", s_plot_names_buf);
    }
}

#define PLOT_DATA_PUSH(data, size)                           \
    std::memcpy(&plot_data[plot_data_size], (data), (size)); \
    plot_data_size += (size);

static void Plot_MakeFrame_SerialPlot()
{
    plot_data_size = 0;

    uint8_t FRAME_HEADER[] = {0xAB, (uint8_t)(plot_channel_n * sizeof(float))};
    PLOT_DATA_PUSH(FRAME_HEADER, sizeof(FRAME_HEADER));

    PLOT_DATA_PUSH(plot_channels, plot_channel_n * sizeof(float));
}

static void Plot_MakeFrame_Vofa()
{
    plot_data_size = 0;

    PLOT_DATA_PUSH(plot_channels, plot_channel_n * sizeof(float));

    constexpr uint8_t FRAME_TAIL[] = {0x00, 0x00, 0x80, 0x7F};
    PLOT_DATA_PUSH(FRAME_TAIL, sizeof(FRAME_TAIL));
}

#undef PLOT_DATA_PUSH

static void Plot_Transmit_UART()
{
#ifdef PLOT_USE_UART
    plot_uart_sender.WriteData(plot_data, plot_data_size);
    plot_uart_sender.Handle();
#endif
}

static void Plot_Transmit_RTT()
{
    if (SEGGER_RTT_GetAvailWriteSpace(RTT_PLOT_BUFFER_INDEX) >= plot_data_size)
    {
        SEGGER_RTT_WriteSkipNoLock(RTT_PLOT_BUFFER_INDEX, plot_data, plot_data_size);
    }
}

void Plot_Service(uint32_t)
{
    // 检查并汇报数据不可用的模块
    static uint32_t last_check_time = 0;
    if (HAL_GetTick() - last_check_time >= 5000)
    {
        Plot_CheckAvailability();

        last_check_time = HAL_GetTick();
    }

    // 收集各模块的通道值
    Plot_CollectValues();
    if (plot_channel_n == 0)
        return;

    // 按协议组成数据帧
#if defined(PLOT_USE_SERIAL_PLOT)
    Plot_MakeFrame_SerialPlot();
#elif defined(PLOT_USE_VOFA)
    Plot_MakeFrame_Vofa();
#endif

    // 发送数据帧
#if defined(PLOT_USE_RTT)
    Plot_Transmit_RTT();
#elif defined(PLOT_USE_UART)
    Plot_Transmit_UART();
#endif
}

#pragma endregion

#pragma region Plot Debug Command

#ifdef ENABLE_DEBUG_COMMAND

static void Plot_DebugCmd_List()
{
    // 协议类型、通讯方式
#if defined(PLOT_USE_SERIAL_PLOT)
    DebugCmd_Feedback(CMD_FEEDBACK_INFO, "Plot software: SerialPlot");
#elif defined(PLOT_USE_VOFA)
    DebugCmd_Feedback(CMD_FEEDBACK_INFO, "Plot software: VOFA / PlotJuggler");
#endif

#if defined(PLOT_USE_UART)
        uint32_t uart_baudrate = UartManager::GetHandleByID(PLOT_UART_ID)->Init.BaudRate;
    DebugCmd_Feedback(CMD_FEEDBACK_INFO, "Plot route   : UART%u (baudrate %u)", PLOT_UART_ID, uart_baudrate);
#elif defined(PLOT_USE_RTT)
    DebugCmd_Feedback(CMD_FEEDBACK_INFO, "Plot route   : RTT Ch1");
#endif

    // 模块列表
    DebugCmd_FeedbackBegin(CMD_FEEDBACK_INFO, "Module(s)    : ");
    uint32_t module_n = 0;
    for (uint32_t module_i = 0; module_i < PLOT_MODULES_MAX_N; module_i++)
    {
        auto& module = plot_modules[module_i];
        if (!module.enabled)
            continue;

        if (module_n != 0)
            MyLog_WriteDirect(", ");
        MyLog_WriteDirect(module.module_name);

        module_n++;
    }

    if (module_n == 0)
        MyLog_WriteDirect("(none)");
    MyLog_WriteDirect("\r\n");

    if (module_n == 0)
    {
        DebugCmd_Feedback(CMD_FEEDBACK_WARN, "Plot modules are not specified.");
        DebugCmd_Feedback(CMD_FEEDBACK_HINT, "Use \"plot <module1> <module2> ...\" to specify plot modules.");

        return;
    }

    // 通道列表
    DebugCmd_Feedback(CMD_FEEDBACK_INFO, "--- %d channel(s) ---", (int)plot_channel_n);
    uint32_t channels_i = 0;
    for (uint32_t module_i = 0; module_i < PLOT_MODULES_MAX_N; module_i++)
    {
        auto& module = plot_modules[module_i];
        if (!module.enabled)
            continue;

        for (uint32_t j = 0; j < module.channel_n; j++)
        {
            if (module.descriptions[j] != nullptr)
                DebugCmd_Feedback(CMD_FEEDBACK_INFO, "[%u]\t%.3g\t%s/%s", channels_i, module.values[j], module.module_name, module.descriptions[j]);
            else
                DebugCmd_Feedback(CMD_FEEDBACK_INFO, "[%u]\t%.3g\t%s/%u", channels_i, module.values[j], module.module_name, j);

            channels_i++;
        }
    }

    if (channels_i == 0)
        DebugCmd_Feedback(CMD_FEEDBACK_INFO, "(empty)");

    // 汇报数据不可用的模块
    Plot_CheckAvailability(true);
}

static void Plot_DebugCmd_InfoForScript()
{
    TASK_CRITICAL
    {
#if defined(PLOT_USE_RTT)
        MyLog_PrintfDirect(RTT_CTRL_RESET "##PLOT_INFO_BEGIN{RTT}{");
#elif defined(PLOT_USE_UART)
        uint32_t uart_baudrate = UartManager::GetHandleByID(PLOT_UART_ID)->Init.BaudRate;
        MyLog_PrintfDirect(RTT_CTRL_RESET "##PLOT_INFO_BEGIN{UART,%u}{", uart_baudrate);
#endif

        for (uint32_t module_i = 0; module_i < PLOT_MODULES_MAX_N; module_i++)
        {
            auto& module = plot_modules[module_i];
            if (!module.enabled)
                continue;

            for (uint32_t j = 0; j < module.channel_n; j++)
            {
                if (module.descriptions[j] != nullptr)
                    MyLog_PrintfDirect("%s/%s,", module.module_name, module.descriptions[j]);
                else
                    MyLog_PrintfDirect("%s/%d,", module.module_name, (int)j);
            }
        }

        MyLog_PrintfDirect("}PLOT_INFO_END##\r\n");
    }

    s_debug_cmd_feedback_flag = true;
}

static void Plot_DebugCmd_SetModules(const DebugCmd_Args& args)
{
    if (args.argc - 1 > PLOT_MODULES_MAX_N)
    {
        DebugCmd_Feedback(CMD_FEEDBACK_ERROR, "Too many plot modules (%d max).", (int)PLOT_MODULES_MAX_N);
        DebugCmd_Feedback(CMD_FEEDBACK_HINT, "Modify PLOT_MODULES_MAX_N in Plot_Config.h.");
        return;
    }

    Plot_ResetModules();
    TASK_CRITICAL
    {
        for (uint32_t i = 0; i < args.argc - 1; i++)
        {
            auto& module = plot_modules[i];
            std::strncpy(module.module_name, args.argv[i + 1], sizeof(module.module_name));
            module.enabled = true;
        }
    }

    DebugCmd_Feedback(CMD_FEEDBACK_SUCCESS, "Plot modules updated.");
}

static void Plot_DebugCmd_Main(void*, const DebugCmd_Args& args)
{
#ifdef ENABLE_PLOT

    // plot / plot ls - 模块列表
    if (args.argc == 1 || (args.argc == 2 && std::strcmp(args.argv[1], "ls") == 0))
    {
        Plot_DebugCmd_List();
        return;
    }

    // plot __info - 向脚本显示模块列表
    if (args.argc == 2 && std::strcmp(args.argv[1], "__info") == 0)
    {
        Plot_DebugCmd_InfoForScript();
        return;
    }

    // plot <module1> <module2> ... - 设置绘图模块
    Plot_DebugCmd_SetModules(args);

#else

    DebugCmd_Feedback(CMD_FEEDBACK_ERROR, "Plot is disabled by configuration.");
    DebugCmd_Feedback(CMD_FEEDBACK_HINT, "Enable it in Plot_Config.h.");

#endif
}

#endif

#pragma endregion

static_assert(std::size(PLOT_MODULES) <= PLOT_MODULES_MAX_N, "Too many plot modules.");

void Plot_Init()
{
#ifdef ENABLE_PLOT

    // 设置初始绘图模块
    Plot_ResetModules();
    for (uint32_t i = 0; i < std::size(PLOT_MODULES); i++)
    {
        if (PLOT_MODULES[i] == nullptr)
            break;

        auto& module = plot_modules[i];
        std::strncpy(module.module_name, PLOT_MODULES[i], sizeof(module.module_name));
        module.enabled = true;
    }

#ifdef PLOT_USE_UART
    plot_uart_sender.Init(PLOT_UART_ID, 128, 0);
#endif

#endif

#ifdef ENABLE_DEBUG_COMMAND
    DebugCmd_RegisterProvider("plot", Plot_DebugCmd_Main, nullptr);
#endif
}

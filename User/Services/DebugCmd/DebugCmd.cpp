#include "DebugCmd.h"

#include <cassert>
#include <cstring>
#include "IRQ.h"
#include "Logging.h"
#include "Debug_Config.h"

static DebugCmd_Provider s_providers[DEBUG_CMD_PROVIDERS_MAX_N];
static size_t s_providers_n;

bool s_debug_cmd_feedback_flag = false;

void DebugCmd_RegisterProvider(const char* arg0, DebugCmd_Callback* callback, void* context)
{
#ifdef ENABLE_DEBUG_COMMAND

    assert(s_providers_n < DEBUG_CMD_PROVIDERS_MAX_N);
    assert(callback != nullptr);

    s_providers[s_providers_n++] = {
        .arg0 = arg0,
        .callback = callback,
        .context = context
    };

#endif
}

static void DebugCmd_DispatchCommand(const DebugCmd_Args& args)
{
    s_debug_cmd_feedback_flag = false;

    if (args.argc == 0)
        return;

    // 打印回显
    TASK_CRITICAL
    {
        MyLog_WriteDirect(RTT_CTRL_RESET RTT_CTRL_TEXT_BRIGHT_WHITE "> ");
        for (uint32_t i = 0; i < args.argc; i++)
        {
            MyLog_WriteDirect(args.argv[i]);
            MyLog_WriteDirect(" ");
        }
        MyLog_WriteDirect("\r\n");
    }

    // 匹配命令提供者
    for (uint32_t i = 0; i < s_providers_n; i++)
    {
        auto& provider = s_providers[i];
        if (std::strcmp(provider.arg0, args.argv[0]) == 0)
        {
            (*provider.callback)(provider.context, args);
            goto feedback_check;
        }
    }

    DebugCmd_Feedback(CMD_FEEDBACK_ERROR, "Unknown command: \"%s\"", args.argv[0]);
    DebugCmd_FeedbackBegin(CMD_FEEDBACK_HINT, "Available commands: ");
    for (uint32_t i = 0; i < s_providers_n; i++)
    {
        if (i != 0)
            MyLog_WriteDirect(", ");
        MyLog_WriteDirect(s_providers[i].arg0);
    }
    MyLog_WriteDirect("\r\n");

feedback_check:
    if (!s_debug_cmd_feedback_flag)
    {
        DebugCmd_Feedback(CMD_FEEDBACK_INFO, "(command finished with no output)");
    }
}

static bool IsArgSeparator(char c)
{
    return c == 0 || c == ' ' || c == '\t' || c == ',';
}

static DebugCmd_Args DebugCmd_ParseSingleCommand(char* text)
{
    DebugCmd_Args result = {.argc = 0, .argv = {nullptr}};

    uint32_t arg_start_i = 0, arg_length = 0;
    for (uint32_t i = 0; text[i] != 0; i++)
    {
        if (IsArgSeparator(text[i]))
        {
            text[i] = 0;

            if (arg_length > 0)
                result.argv[result.argc++] = &text[arg_start_i];

            arg_length = 0, arg_start_i = i + 1;
        }
        else
        {
            arg_length++;
        }

        if (result.argc == DEBUG_CMD_ARGS_MAX_N)
            break;
    }

    if (arg_length > 0 && result.argc < DEBUG_CMD_ARGS_MAX_N)
        result.argv[result.argc++] = &text[arg_start_i];

    return result;
}

static bool IsCommandSeparator(char c)
{
    return c == 0 || c == '\r' || c == '\n' || c == ';' || c == '&' || c == '|';
}

static void DebugCmd_ParseText(char* text, size_t text_length)
{
    uint32_t command_start_i = 0, command_length = 0;
    for (uint32_t i = 0; i <= text_length; i++)
    {
        if (IsCommandSeparator(text[i]))
        {
            text[i] = 0;

            if (command_length > 0)
            {
                auto args = DebugCmd_ParseSingleCommand(&text[command_start_i]);
                DebugCmd_DispatchCommand(args);
            }

            command_start_i = i + 1, command_length = 0;
        }
        else
        {
            command_length++;
        }
    }
}

void DebugCmd_OnTextReceived(const char* text, size_t text_length)
{
#ifdef ENABLE_DEBUG_COMMAND

    static char s_buffer[DEBUG_CMD_BUF_SIZE];

    text_length = std::min(text_length, DEBUG_CMD_BUF_SIZE - 1);
    std::memcpy(s_buffer, text, text_length);
    s_buffer[text_length] = 0;

    DebugCmd_ParseText(s_buffer, text_length);

#endif
}

void DebugCmd_Impl::Init_DebugCmd(const char* arg0)
{
    assert(!_debug_cmd_initialized);
    _debug_cmd_initialized = true;

    DebugCmd_RegisterProvider(arg0, DebugCmd_Impl_Wrapper, this);
}

void DebugCmd_Impl::DebugCmd_Impl_Wrapper(void* context, const DebugCmd_Args& args)
{
    auto* this_ = (DebugCmd_Impl*)context;
    this_->DebugCmd_Callback(args);
}

#ifndef DEBUG_CMD_H
#define DEBUG_CMD_H

#include <cstddef>
#include <cstdint>
#include "SEGGER_RTT.h"
#include "Logging.h"

constexpr size_t DEBUG_CMD_ARGS_MAX_N = 8;
constexpr size_t DEBUG_CMD_PROVIDERS_MAX_N = 32;
constexpr size_t DEBUG_CMD_BUF_SIZE = 256;

/**
 * @brief 调试指令参数
 */
struct DebugCmd_Args
{
    size_t argc;                             // 参数数量
    const char* argv[DEBUG_CMD_ARGS_MAX_N];  // 参数列表
};

using DebugCmd_Callback = void(void* context, const DebugCmd_Args& args);

struct DebugCmd_Provider
{
    const char* arg0 = nullptr;
    DebugCmd_Callback* callback;
    void* context;
};

/**
 * @brief 注册一个调试指令
 * @param arg0 命令名 (argv[0])
 * @param callback 回调函数
 * @param context 传递给回调函数的上下文指针
 */
void DebugCmd_RegisterProvider(const char* arg0, DebugCmd_Callback* callback, void* context);

void DebugCmd_OnTextReceived(const char* text, size_t text_length);

void DebugCmd_InitReceivers();
void DebugCmd_HandleReceivers(uint32_t);

#define CMD_FEEDBACK_SUCCESS RTT_CTRL_TEXT_BRIGHT_GREEN
#define CMD_FEEDBACK_ERROR RTT_CTRL_TEXT_BRIGHT_RED
#define CMD_FEEDBACK_WARN RTT_CTRL_TEXT_BRIGHT_YELLOW
#define CMD_FEEDBACK_INFO RTT_CTRL_TEXT_BRIGHT_WHITE
#define CMD_FEEDBACK_HINT RTT_CTRL_TEXT_BRIGHT_CYAN

extern bool s_debug_cmd_feedback_flag;
#define DebugCmd_Feedback(color, fmt, ...) MyLog_PrintfDirect(RTT_CTRL_RESET color "  < " fmt "\r\n", ##__VA_ARGS__), s_debug_cmd_feedback_flag = true
#define DebugCmd_FeedbackBegin(color, fmt, ...) MyLog_PrintfDirect(RTT_CTRL_RESET color "  < " fmt, ##__VA_ARGS__), s_debug_cmd_feedback_flag = true

/**
 * @brief 调试指令实现接口
 */
class DebugCmd_Impl
{
private:
    bool _debug_cmd_initialized = false;

public:
    virtual ~DebugCmd_Impl() = default;

protected:
    /**
     * @brief 调试指令回调函数
     * @param args 参数列表
     * @details 实现者应重写该函数
     */
    virtual void DebugCmd_Callback(const DebugCmd_Args& args) = 0;

    /**
     * @brief 初始化调试指令
     * @param arg0 命令名 (argv[0])
     */
    void Init_DebugCmd(const char* arg0);

private:
    static void DebugCmd_Impl_Wrapper(void* context, const DebugCmd_Args& args);
};

#endif  // DEBUG_CMD_H

#include "Commands.h"

#include <optional>
#include <cstring>
#include "stm32h7xx_hal.h"
#include "DebugCmd.h"
#include "Logging.h"
#include "StopMode.h"
#include "Driver_RTT.h"
#include "Motor_GlobalFlag.h"
#include "MotorTask.h"
#include "Debug_Config.h"

static void MyLog_DebugCmd_Main(void*, const DebugCmd_Args& args)
{
    // log restore - 重置全部设置为默认
    if (args.argc == 2 && std::strcmp(args.argv[1], "restore") == 0)
    {
        MyLog_ResetLevel();

        DebugCmd_Feedback(CMD_FEEDBACK_SUCCESS, "Restored all log settings to default.");
        return;
    }

    // log silent <tag>|* - 关闭带有指定/所有标签的日志
    if (args.argc == 3 && std::strcmp(args.argv[1], "silent") == 0)
    {
        if (std::strcmp(args.argv[2], "*") == 0)
        {
            MyLog_ClearLevel();
            MyLog_SetDefaultLevel(LogLevel::None);

            DebugCmd_Feedback(CMD_FEEDBACK_SUCCESS, "All logs are silent now.");
            return;
        }
        else
        {
            MyLog_SetTagLevel(args.argv[2], LogLevel::None);

            DebugCmd_Feedback(CMD_FEEDBACK_SUCCESS, "Logs with tag \"%s\" is silent now.", args.argv[2]);
            return;
        }
    }

    // log verbose <tag>|* - 将带有指定/所有标签的日志等级设为详细
    if (args.argc == 3 && std::strcmp(args.argv[1], "verbose") == 0)
    {
        if (std::strcmp(args.argv[2], "*") == 0)
        {
            MyLog_ClearLevel();
            MyLog_SetDefaultLevel(LogLevel::Verbose);

            DebugCmd_Feedback(CMD_FEEDBACK_SUCCESS, "All logs are set to verbose level (always display).");
            return;
        }
        else
        {
            MyLog_SetTagLevel(args.argv[2], LogLevel::Verbose);

            DebugCmd_Feedback(CMD_FEEDBACK_SUCCESS, "Logs with tag \"%s\" is set to verbose level (always display).", args.argv[2]);
            return;
        }
    }

    // log only <tag> - 只显示带指定标签的日志
    if (args.argc == 3 && std::strcmp(args.argv[1], "only") == 0)
    {
        MyLog_ClearLevel();
        MyLog_SetDefaultLevel(LogLevel::None);
        MyLog_SetTagLevel(args.argv[2], LogLevel::Verbose);

        DebugCmd_Feedback(CMD_FEEDBACK_SUCCESS, "Only logs with tag \"%s\" will be displayed now.", args.argv[2]);
        return;
    }

    DebugCmd_Feedback(CMD_FEEDBACK_ERROR, "Invalid argument.");
    DebugCmd_Feedback(CMD_FEEDBACK_HINT, "\"log restore\"         - Restore all log settings to default");
    DebugCmd_Feedback(CMD_FEEDBACK_HINT, "\"log silent <tag>|*\"  - Silent logs with this tag (or all tags for *)");
    DebugCmd_Feedback(CMD_FEEDBACK_HINT, "\"log verbose <tag>|*\" - Display verbose logs with this tag (or all tags for *)");
    DebugCmd_Feedback(CMD_FEEDBACK_HINT, "\"log only <tag>\"      - Only display logs with this tag");
}

static void Reboot_Command(void*, const DebugCmd_Args&)
{
    // reboot - 重启程序
    // 为保证安全，仅允许在急停状态下使用；需二次确认

    if (!StopMode::stop.IsStop())
    {
        DebugCmd_Feedback(CMD_FEEDBACK_ERROR, "Please enter STOP mode before reboot.");
        return;
    }

    static std::optional<uint32_t> last_call_time = std::nullopt;
    uint32_t now_time = HAL_GetTick();
    if (!last_call_time.has_value() || now_time - *last_call_time >= 20000)
    {
        last_call_time = now_time;

        DebugCmd_Feedback(CMD_FEEDBACK_HINT, "This command will reboot the program.");
        DebugCmd_Feedback(CMD_FEEDBACK_HINT, "Type \"reboot\" again to confirm.");
        return;
    }

    __disable_irq();

    DebugCmd_Feedback(CMD_FEEDBACK_SUCCESS, "System reboot :(");
    RTT_Flush();

    NVIC_SystemReset();
}

#pragma region Motor

static const char* ONLINE_TEXT = RTT_CTRL_TEXT_BRIGHT_GREEN "Online" RTT_CTRL_TEXT_BRIGHT_WHITE;
static const char* OFFLINE_TEXT = RTT_CTRL_TEXT_BRIGHT_RED "Offline" RTT_CTRL_TEXT_BRIGHT_WHITE;

static const char* ENABLED_TEXT = RTT_CTRL_TEXT_BRIGHT_GREEN "Enabled" RTT_CTRL_TEXT_BRIGHT_WHITE;
static const char* DISABLED_TEXT = RTT_CTRL_TEXT_BRIGHT_RED "Disabled" RTT_CTRL_TEXT_BRIGHT_WHITE;

static void Motor_DebugCmd_List()
{
    if (!g_motor_enable_flag.load())
    {
        DebugCmd_Feedback(CMD_FEEDBACK_WARN, "Motors are disabled globally.");
    }

    DebugCmd_Feedback(CMD_FEEDBACK_INFO, "--- %d motor(s) ---", (int)g_motor_count.load());

    bool any_motor_force_disabled = false;
    for (uint32_t i = 0; i < g_motor_count.load(); i++)
    {
        auto* motor = g_motor_registry[i];

        const char* color;
        if (motor->Working())
            color = RTT_CTRL_TEXT_BRIGHT_GREEN;
        else if (motor->Online())
            color = RTT_CTRL_TEXT_BRIGHT_YELLOW;
        else
            color = RTT_CTRL_TEXT_BRIGHT_RED;

        static const char* FORCE_DISABLED_TEXT = RTT_CTRL_BG_BRIGHT_RED RTT_CTRL_TEXT_BRIGHT_WHITE "force-disabled";
        bool is_force_disabled = Motor_Base::__ForceDisableFlag(motor);
        any_motor_force_disabled |= is_force_disabled;
        DebugCmd_Feedback(CMD_FEEDBACK_INFO, "  %s%s %s", color, motor->GetName() ?: "(unnamed)", is_force_disabled ? FORCE_DISABLED_TEXT : "");
    }

    if (g_motor_count.load() == 0)
        DebugCmd_Feedback(CMD_FEEDBACK_INFO, "(empty)");

    if (any_motor_force_disabled)
        DebugCmd_Feedback(CMD_FEEDBACK_HINT, "Some motor(s) are force-disabled. Use \"motor disable <name>\" to restore.");
}

static std::optional<Motor_Base*> FindMotorByName(const char* motor_name)
{
    for (uint32_t i = 0; i < g_motor_count.load(); i++)
    {
        if (g_motor_registry[i]->GetName() != nullptr && std::strcmp(g_motor_registry[i]->GetName(), motor_name) == 0)
        {
            return g_motor_registry[i];
        }
    }

    return std::nullopt;
}

static void Motor_DebugCmd_Details(Motor_Base* motor)
{
    const char* name = motor->GetName() ?: "(unnamed)";
    DebugCmd_Feedback(CMD_FEEDBACK_INFO, "%s (%s): %s %s", name, motor->GetMotorTrait().name, motor->Online() ? ONLINE_TEXT : OFFLINE_TEXT, motor->Enabled() ? ENABLED_TEXT : DISABLED_TEXT);

    if (Motor_Base::__ForceDisableFlag(motor))
    {
        DebugCmd_Feedback(CMD_FEEDBACK_WARN, "This motor is force-disabled by user.");
        DebugCmd_Feedback(CMD_FEEDBACK_HINT, "Use \"motor disable %s\" to restore.", name);
    }

    if (motor->Online())
    {
        auto& feedback = motor->GetFeedback();
        DebugCmd_Feedback(CMD_FEEDBACK_INFO, "Feedback: %.2fdeg / %.2frpm / %.2fNm", feedback.angle, feedback.speed, feedback.torque);
        DebugCmd_Feedback(CMD_FEEDBACK_INFO, "Encoder : %.2fdeg / %.2frpm", feedback.encoder_angle, feedback.encoder_speed);

        auto& motor_para = motor->GetMotorPara();
        if (motor_para.use_angle_limit)
        {
            float L = motor_para.angle_limit_min, R = motor_para.angle_limit_max;
            float now = feedback.encoder_angle;

            bool within_limit = (L <= now && now <= R) || (L <= now - 360.0f && now - 360.0f <= R);
            if (!within_limit)
                DebugCmd_Feedback(CMD_FEEDBACK_INFO, "Limit   : " RTT_CTRL_TEXT_BRIGHT_YELLOW "Exceeded" RTT_CTRL_TEXT_BRIGHT_WHITE " [%.2lf, %2.lf]", L, R);
            else
                DebugCmd_Feedback(CMD_FEEDBACK_INFO, "Limit   : Safe [%.2lf, %2.lf]", L, R);
        }
    }
}

static void Motor_DebugCmd_ForceDisable(Motor_Base* motor)
{
    auto* name = motor->GetName() ?: "(unnamed)";

    bool& force_disable_flag = Motor_Base::__ForceDisableFlag(motor);
    if (!force_disable_flag)
    {
        force_disable_flag = true;

        DebugCmd_Feedback(CMD_FEEDBACK_SUCCESS, "Motor \"%s\" is force-disabled now.", name);
        DebugCmd_Feedback(CMD_FEEDBACK_HINT, "Use \"motor disable %s\" to restore.", name);
    }
    else
    {
        force_disable_flag = false;

        DebugCmd_Feedback(CMD_FEEDBACK_SUCCESS, "Motor \"%s\" works normally now.", name);
    }
}

static void Motor_DebugCmd_Main(void*, const DebugCmd_Args& args)
{
    // motor / motor ls - 列出所有电机
    if (args.argc == 1 || (args.argc == 2 && std::strcmp(args.argv[1], "ls") == 0))
    {
        Motor_DebugCmd_List();
        return;
    }

    // motor disable <name> - 强制失能/恢复某个电机
    if (args.argc == 3 && std::strcmp(args.argv[1], "disable") == 0)
    {
        if (auto motor = FindMotorByName(args.argv[2]))
        {
            Motor_DebugCmd_ForceDisable(motor.value());
        }
        else
        {
            DebugCmd_Feedback(CMD_FEEDBACK_ERROR, "Unknown motor name \"%s\".", args.argv[2]);
        }
        return;
    }

    // motor <name> - 某个电机的详细信息
    if (args.argc == 2)
    {
        if (auto motor = FindMotorByName(args.argv[1]))
        {
            Motor_DebugCmd_Details(motor.value());
            return;
        }
    }

    // 无效参数 - 显示帮助信息
    DebugCmd_Feedback(CMD_FEEDBACK_ERROR, "Invalid argument.");
    DebugCmd_Feedback(CMD_FEEDBACK_HINT, "\"motor ls\"             - List all motors");
    DebugCmd_Feedback(CMD_FEEDBACK_HINT, "\"motor <name>\"         - Show details of a motor");
    DebugCmd_Feedback(CMD_FEEDBACK_HINT, "\"motor disable <name>\" - Force-disable a motor (or restore it)");
}

#pragma endregion

void Init_Commands()
{
#ifdef ENABLE_DEBUG_COMMAND
    DebugCmd_RegisterProvider("log", MyLog_DebugCmd_Main, nullptr);
    DebugCmd_RegisterProvider("reboot", Reboot_Command, nullptr);
    DebugCmd_RegisterProvider("motor", Motor_DebugCmd_Main, nullptr);
#endif
}

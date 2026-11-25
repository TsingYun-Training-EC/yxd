#include "Logging.h"

#include <cstring>
#include <cstdio>
#include <iterator>
#include "cmsis_os2.h"
#include "Logging_Config.h"
#include "IRQ.h"
#include "SEGGER_RTT.h"
#include "Driver_RTT.h"

#define MYLOG_TAG_MAX_LEN 16

#define MYLOG_NEWLINE "\r\n"
#define MYLOG_NEWLINE_LEN 2

#define MYLOG_LINE_BUF_SIZE 200

#define MYLOG_TAG_SLOTS 16

#define MYLOG_LINE_HEAD_LEN 9
#define MYLOG_HEAD_ASSERT (RTT_CTRL_TEXT_BRIGHT_RED "A/")
#define MYLOG_HEAD_ERROR (RTT_CTRL_TEXT_BRIGHT_RED "E/")
#define MYLOG_HEAD_WARN (RTT_CTRL_TEXT_BRIGHT_YELLOW "W/")
#define MYLOG_HEAD_INFO (RTT_CTRL_TEXT_BRIGHT_WHITE "I/")
#define MYLOG_HEAD_DEBUG (RTT_CTRL_TEXT_BRIGHT_CYAN "D/")
#define MYLOG_HEAD_VERBOSE (RTT_CTRL_TEXT_BRIGHT_CYAN "V/")

static const char* MYLOG_LINE_HEADS[] = {nullptr, MYLOG_HEAD_ASSERT, MYLOG_HEAD_ERROR, MYLOG_HEAD_WARN, MYLOG_HEAD_INFO, MYLOG_HEAD_DEBUG, MYLOG_HEAD_VERBOSE};

static char s_log_line_buf[MYLOG_LINE_BUF_SIZE];

static uint32_t s_tag_count;
static std::pair<uint32_t, LogLevel> s_tag_levels[MYLOG_TAG_SLOTS];
static LogLevel s_default_log_level;

void MyLog_Init()
{
    MyLog_ResetLevel();
}

void MyLog_ClearLevel()
{
    s_tag_count = 0;
    s_default_log_level = LogLevel::Info;
}

void MyLog_ResetLevel()
{
    MyLog_ClearLevel();

    for (uint32_t i = 0; i < std::size(VERBOSE_LOG_MODULES); i++)
    {
        MyLog_SetTagLevel(VERBOSE_LOG_MODULES[i], LogLevel::Verbose);
    }
}

void MyLog_SetTagLevel(const char* tag, LogLevel level)
{
    uint32_t tag_hash = FNV1a32(tag);

    for (uint32_t i = 0; i < s_tag_count; i++)
    {
        if (tag_hash == s_tag_levels[i].first)
        {
            s_tag_levels[i].second = level;
            return;
        }
    }

    if (s_tag_count < MYLOG_TAG_SLOTS)
    {
        s_tag_levels[s_tag_count++] = {tag_hash, level};
    }
    else
    {
        elog_warn("Logging", "Log tag slots are full.");
    }
}

void MyLog_SetDefaultLevel(LogLevel level)
{
    s_default_log_level = level;
}

void MyLog_Write(const char* data, size_t data_length)
{
#ifdef LOG_OUTPUT_USE_RTT

    if (RTT_Initialized)
    {
        SEGGER_RTT_WriteSkipNoLock(0, data, data_length);
    }

#endif
}

void MyLog_Output(const char* tag, uint32_t tag_hash, LogLevel level, const char* fmt, ...)
{
    va_list fmt_args;
    va_start(fmt_args, fmt);

    // 判断当前标签的最低输出等级
    LogLevel min_level = s_default_log_level;
    for (uint32_t i = 0; i < s_tag_count; i++)
    {
        if (tag_hash == s_tag_levels[i].first)
        {
            min_level = s_tag_levels[i].second;
            break;
        }
    }

    if (level > min_level)
        goto cleanup;

    TASK_CRITICAL
    {
        uint32_t buf_cnt = 0;

        // 行首: ANSI颜色代码 + 等级 (固定9字符)
        std::memcpy(s_log_line_buf, MYLOG_LINE_HEADS[(int)level], MYLOG_LINE_HEAD_LEN);
        buf_cnt += MYLOG_LINE_HEAD_LEN;

        // 标签 (对齐至8字符)
        uint32_t tag_i = 0;
        for (; tag[tag_i] != 0 && tag_i < MYLOG_TAG_MAX_LEN; tag_i++)
            s_log_line_buf[buf_cnt + tag_i] = tag[tag_i];
        for (; tag_i < MYLOG_TAG_MAX_LEN; tag_i++)
            s_log_line_buf[buf_cnt + tag_i] = ' ';
        buf_cnt += MYLOG_TAG_MAX_LEN;

        s_log_line_buf[buf_cnt++] = ' ';
        s_log_line_buf[buf_cnt++] = '[';

        // 时间戳 整数部分
        uint32_t timestamp = osKernelGetTickCount();
        buf_cnt += std::sprintf(&s_log_line_buf[buf_cnt], "%u", (uint32_t)(timestamp / 1000));

        s_log_line_buf[buf_cnt++] = '.';

        // 时间戳 三位小数
        s_log_line_buf[buf_cnt++] = '0' + timestamp / 100 % 10;
        s_log_line_buf[buf_cnt++] = '0' + timestamp / 10 % 10;
        s_log_line_buf[buf_cnt++] = '0' + timestamp % 10;

        s_log_line_buf[buf_cnt++] = ']';
        s_log_line_buf[buf_cnt++] = ' ';

        // 日志内容
        buf_cnt += std::vsnprintf(&s_log_line_buf[buf_cnt], MYLOG_LINE_BUF_SIZE - buf_cnt - MYLOG_NEWLINE_LEN, fmt, fmt_args);

        // 换行
        s_log_line_buf[buf_cnt++] = '\r';
        s_log_line_buf[buf_cnt++] = '\n';

        // 调用日志输出
        MyLog_Write(s_log_line_buf, buf_cnt);
    }

cleanup:
    va_end(fmt_args);
}

void MyLog_PrintfDirect(const char* fmt, ...)
{
    va_list fmt_args;
    va_start(fmt_args, fmt);

    TASK_CRITICAL
    {
        uint32_t buf_cnt = std::vsnprintf(s_log_line_buf, MYLOG_LINE_BUF_SIZE, fmt, fmt_args);
        MyLog_Write(s_log_line_buf, buf_cnt);
    }

    va_end(fmt_args);
}

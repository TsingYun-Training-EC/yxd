#ifndef LOGGING_H
#define LOGGING_H

#include <cstdint>
#include "StringHash.h"

enum class LogLevel : uint8_t
{
    None = 0,
    Assert = 1,
    Error = 2,
    Warn = 3,
    Info = 4,
    Debug = 5,
    Verbose = 6
};

void MyLog_Init();
void MyLog_ClearLevel();
void MyLog_ResetLevel();
void MyLog_SetTagLevel(const char* tag, LogLevel level);
void MyLog_SetDefaultLevel(LogLevel level);
void MyLog_Write(const char* data, size_t data_length);
void MyLog_Output(const char* tag, uint32_t tag_hash, LogLevel level, const char* fmt, ...);

template<uint32_t VALUE>
constexpr uint32_t __ConstexprWrapper = VALUE;

#define MYLOG_OUTPUT(level, tag, fmt, ...) MyLog_Output(tag, __ConstexprWrapper<FNV1a32_Constexpr(tag)>, level, fmt, ##__VA_ARGS__)

#define __elog_assert(tag, fmt, ...) MYLOG_OUTPUT(LogLevel::Assert, tag, fmt, ##__VA_ARGS__)
#define elog_error(tag, fmt, ...) MYLOG_OUTPUT(LogLevel::Error, tag, fmt, ##__VA_ARGS__)
#define elog_warn(tag, fmt, ...) MYLOG_OUTPUT(LogLevel::Warn, tag, fmt, ##__VA_ARGS__)
#define elog_info(tag, fmt, ...) MYLOG_OUTPUT(LogLevel::Info, tag, fmt, ##__VA_ARGS__)
#define elog_debug(tag, fmt, ...) MYLOG_OUTPUT(LogLevel::Debug, tag, fmt, ##__VA_ARGS__)
#define elog_verbose(tag, fmt, ...) MYLOG_OUTPUT(LogLevel::Verbose, tag, fmt, ##__VA_ARGS__)

void MyLog_PrintfDirect(const char* fmt, ...);
#define MyLog_WriteDirect(str) MyLog_Write(str, std::strlen(str))

void MyLog_InitDebugCmd();

#endif  // LOGGING_H

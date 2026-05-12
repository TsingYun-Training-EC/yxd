#include "Logging.h"

#include "elog.h"

void Logging_FilterConfig()
{
    // 设置各标签日志最低输出等级
    elog_set_filter_tag_lvl("System", ELOG_LVL_INFO);
    elog_set_filter_tag_lvl("Chassis", ELOG_LVL_INFO);

    // 设置默认日志最低输出等级 (仅对未配置的标签生效)
    elog_set_filter_lvl(ELOG_LVL_INFO);
}

void Logging_Init()
{
    // 初始化elog
    // 配置应当写在elog_init()和elog_start()之间
    elog_init();

    // 设置各级日志格式
    constexpr auto FMT_DEFAULT = ELOG_FMT_LVL | ELOG_FMT_TAG | ELOG_FMT_TIME;
    constexpr auto FMT_DETAILED = ELOG_FMT_ALL & ~ELOG_FMT_P_INFO & ~ELOG_FMT_T_INFO;
    elog_set_fmt(ELOG_LVL_ASSERT, FMT_DEFAULT);
    elog_set_fmt(ELOG_LVL_ERROR, FMT_DEFAULT);
    elog_set_fmt(ELOG_LVL_WARN, FMT_DEFAULT);
    elog_set_fmt(ELOG_LVL_INFO, FMT_DEFAULT);
    elog_set_fmt(ELOG_LVL_DEBUG, FMT_DEFAULT);
    elog_set_fmt(ELOG_LVL_VERBOSE, FMT_DETAILED);

    // 配置过滤条件
    Logging_FilterConfig();

    // 使能颜色输出
    elog_set_text_color_enabled(true);

    // 启动elog
    // elog_start();
}

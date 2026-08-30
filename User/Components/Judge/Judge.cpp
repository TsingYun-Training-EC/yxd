#include "Judge.h"

void Judge::Init()
{
#ifdef JUDGE_NORMAL
    normal.route_name = "NORMAL";
    normal.uart_id = JUDGE_NORMAL_UART_ID;
    normal.use_remote_frame = false;
    normal.Init();
#endif

#ifdef JUDGE_TRANSMISSION
    transmission.route_name = "TRANSMISSION";
    transmission.uart_id = JUDGE_TRANSMISSION_UART_ID;
    transmission.use_remote_frame = true;
    transmission.Init();
#endif
}

void Judge::Service(uint32_t now_ms)
{
#ifdef JUDGE_NORMAL
    normal.Service(now_ms);
#endif
#ifdef JUDGE_TRANSMISSION
    transmission.Service(now_ms);
#endif
}

bool Judge::HealthCheck()
{
    bool ok = true;
#ifdef JUDGE_NORMAL
    ok &= normal.HealthCheck();
#endif
#ifdef JUDGE_TRANSMISSION
    ok &= transmission.HealthCheck();
#endif
    return ok;
}

TaskPara Judge::GetTaskPara()
{
    return {
        .period_ms = 1,
        .stack_words = 2048,
        .priority = kPriorityControl
    };
}

Judge Judge::judge{};

#include "StopMode.h"

#include <cassert>
#include "Motor_GlobalFlag.h"
#include "BoardLinkTask.h"
#include "elog.h"

void StopMode::Service(uint32_t now_ms)
{
    self_stop = false;
    stop_reason_str = nullptr;

    // 用户急停判定逻辑
    StopCheck_UserLogic();

    // 更新双板状态
#ifdef DUAL_BOARD
    UpdateOtherBoardState();
#endif

    // 急停总逻辑
    StopState state;
    if (self_stop)
    {
        state = StopState::Stop_Self;
    }
#if DUAL_BOARD
    else if (!other_board_online)
    {
        state = StopState::Stop_Comm;
        stop_reason_str = "Board comm lost";
    }
    else if (other_board_state == StopState::Stop_Self)
    {
        state = StopState::Stop_Other;
        stop_reason_str = "Stop requested by other board";
    }
#endif
    else
    {
        state = StopState::Working;
    }

    this->state.store(state, std::memory_order_acq_rel);

#ifdef DUAL_BOARD
    SyncStopState();
#endif

    // 进入/退出急停
    bool now_stop = state != StopState::Working;
    if (last_stop && !now_stop)  // 退出急停
    {
        elog_info("StopMode", "Leaving stop state");
        log_report_cd = 0;
        LeaveStop_UserLogic();
    }
    else if (!last_stop && now_stop)  // 进入急停
    {
        elog_info("StopMode", "Entering stop state");
        log_report_cd = 0;
        EnterStop_UserLogic();
    }
    last_stop = now_stop;

    // 用户逻辑
    Service_UserLogic();

    // 急停状态日志记录
    if (now_stop)
    {
        if (log_report_cd > 0)
            log_report_cd--;

        if (log_report_cd == 0)
        {
            const char* stop_src;
            switch (state)
            {
                case StopState::Stop_Self:
                    stop_src = "this board";
                    break;

                case StopState::Stop_Other:
                    stop_src = "other board";
                    break;

                case StopState::Stop_Comm:
                    stop_src = "board comm lost";
                    break;
                    
                default:
                    assert(false);
            }
            elog_info("StopMode", "In stop state (%s): %s", stop_src, stop_reason_str ?: "(unknown)");

            log_report_cd = LOG_REPORT_INTERVAL;
        }
    }
}

bool StopMode::IsStop() const
{
    return state.load(std::memory_order_acq_rel) != StopState::Working;
}

bool StopMode::HealthCheck()
{
    return true;
}

TaskPara StopMode::GetTaskPara()
{
    return {
        .period_ms = 5,
        .stack_words = 1024,
        .priority = kPriorityService
    };
}

const char* StopMode::GetStopReason() const
{
    if (IsStop())
        return stop_reason_str ?: "(unknown)";
    else
        return nullptr;
}

void StopMode::UpdateOtherBoardState()
{
#ifdef DUAL_BOARD
    auto& receiver = BoardLinkTask::link.receiver;

    other_board_online = receiver.Online();
    if (other_board_online)
    {
        other_board_state = receiver.data.stop_state;
    }
#endif
}

void StopMode::SyncStopState() const
{
#ifdef DUAL_BOARD
    auto& transmitter = BoardLinkTask::link.transmitter;
    transmitter.data.stop_state = state.load();
#endif
}

StopMode StopMode::stop{};

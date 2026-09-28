#ifndef STOP_MODE_H
#define STOP_MODE_H

#include <atomic>
#include "Task_Para.h"

/**
 * @brief 程序急停状态
 */
enum class StopState
{
    Working = 0,     // 工作
    Stop_Self = 1,   // 急停 (当前板出现问题)
    Stop_Other = 2,  // 急停 (另一块板急停)
    Stop_Comm = 3    // 急停 (双板通信异常)
};

/**
 * @brief 急停模式逻辑
 */
class StopMode
{
public:
    std::atomic<StopState> state = StopState::Stop_Self;  // 急停状态

private:
    bool other_board_online = false;  // 另一块板是否在线
    StopState other_board_state{};    // 另一块板的状态

    bool self_stop = true;  // 当前板是否要求急停

    const char* stop_reason_str = nullptr;  // 急停原因 (字符串)

    bool last_stop = true;  // 上次是否处于急停状态

    static constexpr uint32_t LOG_REPORT_INTERVAL = 1000;
    uint32_t log_report_cd = 0;

public:
    void Service(uint32_t now_ms);

    bool IsStop() const;

    static bool HealthCheck();

    static TaskPara GetTaskPara();

    const char* GetStopReason() const;

private:
    /**
     * @brief 更新另一块板的状态
     */
    void UpdateOtherBoardState();

    /**
     * @brief 用户急停判定逻辑
     */
    void StopCheck_UserLogic();

    void EnterStop_UserLogic();

    void LeaveStop_UserLogic();

    void Service_UserLogic();

    void SyncStopState() const;

public:
    static StopMode stop;  // 全局静态实例
};

#endif  // STOP_MODE_H

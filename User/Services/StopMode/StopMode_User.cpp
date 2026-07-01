#include "StopMode.h"

#include "Motor_GlobalFlag.h"
#include "Driver_math.h"

#define STOP(REASON)                \
    {                               \
        stop_reason_str = (REASON); \
        self_stop = true;           \
        return;                     \
    }

#ifdef GIMBAL_BOARD

/**
 * @brief 急停判定逻辑
 * @details 默认不急停；判定需要急停时，调用STOP("reason");
 */
void StopMode::StopCheck_UserLogic()
{
}

#endif

#ifdef CHASSIS_BOARD

/**
 * @brief 急停判定逻辑
 * @details 默认不急停；判定需要急停时，调用STOP("reason");
 */
void StopMode::StopCheck_UserLogic()
{
}

#endif

#ifdef SINGLE_BOARD

/**
 * @brief 急停判定逻辑
 * @details 默认不急停；判定需要急停时，调用STOP("reason");
 */
void StopMode::StopCheck_UserLogic()
{
}

#endif

/**
 * @brief 进入急停状态逻辑
 */
void StopMode::EnterStop_UserLogic()
{
}

/**
 * @brief 退出急停状态逻辑
 */
void StopMode::LeaveStop_UserLogic()
{
}

/**
 * @brief 急停主循环自定义逻辑
 */
void StopMode::Service_UserLogic()
{
    bool is_stop = IsStop();

    // 全局电机使能标志
    g_motor_enable_flag.store(!is_stop, std::memory_order_acq_rel);
}

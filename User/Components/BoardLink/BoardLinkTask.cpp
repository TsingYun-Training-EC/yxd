#if defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD) || defined(ARM_BOARD)

#include "BoardLinkTask.h"

#if defined(GIMBAL_BOARD) || defined(ARM_BOARD)
BoardLinkTask::BoardLinkTask() : GtoC(transmitter.data), CtoG(receiver.data)
{
}
#endif

#ifdef CHASSIS_BOARD
BoardLinkTask::BoardLinkTask() : GtoC(receiver.data), CtoG(transmitter.data)
{
}
#endif

void BoardLinkTask::Init()
{
    // 两个方向占用互不重叠的标准 ID 区间；容量另由全局 CAN 设备表检查。
    if (!(uint32_t(GtoC_id_base) + GtoC_Class::FRAME_N <= CtoG_id_base ||
          uint32_t(CtoG_id_base) + CtoG_Class::FRAME_N <= GtoC_id_base))
    {
        elog_error("BoardLink", "Overlapping direction IDs");
        Error_Handler();
        return;
    }
    receiver.can_type = transmitter.can_type = can_type;
    transmitter.watchdog_threshold = receiver.watchdog_threshold;
#if defined(GIMBAL_BOARD) || defined(ARM_BOARD)
    receiver.can_id_base = CtoG_id_base;
    transmitter.can_id_base = GtoC_id_base;

    CtoG_Class::unpack_func = CtoG_Unpack;
    GtoC_Class::pack_func = GtoC_Pack;
#endif

#ifdef CHASSIS_BOARD
    receiver.can_id_base = GtoC_id_base;
    transmitter.can_id_base = CtoG_id_base;

    CtoG_Class::pack_func = CtoG_Pack;
    GtoC_Class::unpack_func = GtoC_Unpack;
#endif

    receiver.Init();
    transmitter.Init();
}

void BoardLinkTask::Service(uint32_t now_ms)
{
    transmitter.Service(now_ms);
}

bool BoardLinkTask::HealthCheck()
{
    return receiver.HealthCheck();
}

TaskPara BoardLinkTask::GetTaskPara()
{
    return {
        .period_ms = 1,
        .stack_words = 512,
        .priority = kPriorityHardRealtime
    };
}

BoardLinkTask BoardLinkTask::link;

#endif  // defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD) || defined(ARM_BOARD)

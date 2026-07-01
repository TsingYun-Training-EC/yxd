#if defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD)

#include "BoardLinkTask.h"

#ifdef GIMBAL_BOARD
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
#ifdef GIMBAL_BOARD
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

#endif  // defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD)

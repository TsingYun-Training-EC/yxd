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
    CtoG_Class::pack_func = CtoG_Pack;
    CtoG_Class::unpack_func = CtoG_Unpack;
    GtoC_Class::pack_func = GtoC_Pack;
    GtoC_Class::unpack_func = GtoC_Unpack;

#ifdef GIMBAL_BOARD
    receiver.can_id_base = BOARD_LINK_CtoG_BASE_ID;
    transmitter.can_id_base = BOARD_LINK_GtoC_BASE_ID;
#endif

#ifdef CHASSIS_BOARD
    receiver.can_id_base = BOARD_LINK_GtoC_BASE_ID;
    transmitter.can_id_base = BOARD_LINK_CtoG_BASE_ID;
#endif

    receiver.Init();
    transmitter.Init();
}

void BoardLinkTask::Service(uint32_t now_ms)
{
#ifdef GIMBAL_BOARD
    GtoC_Collect();
    CtoG_Dispatch();
#endif

#ifdef CHASSIS_BOARD
    CtoG_Collect();
    GtoC_Dispatch();
#endif

    transmitter.Service(now_ms);
}

bool BoardLinkTask::HealthCheck()
{
    return receiver.HealthCheck();
}

void BoardLinkTask::CtoG_Pack(const CtoG_Data& src, CtoG_PackedData& dst)
{
    dst.x = src.x;
}

void BoardLinkTask::CtoG_Unpack(const CtoG_PackedData& src, CtoG_Data& dst)
{
    dst.x = src.x;
}

void BoardLinkTask::GtoC_Pack(const GtoC_Data& src, GtoC_PackedData& dst)
{
    dst.x = src.x;
}

void BoardLinkTask::GtoC_Unpack(const GtoC_PackedData& src, GtoC_Data& dst)
{
    dst.x = src.x;
}

void BoardLinkTask::GtoC_Collect()
{
}

void BoardLinkTask::GtoC_Dispatch()
{
}

void BoardLinkTask::CtoG_Collect()
{
}

void BoardLinkTask::CtoG_Dispatch()
{
}

BoardLinkTask BoardLinkTask::link;

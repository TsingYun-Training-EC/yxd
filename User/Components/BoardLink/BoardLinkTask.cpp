#include "BoardLinkTask.h"

#pragma region Data Pack/Unpack Function

#ifdef GIMBAL_BOARD
void BoardLinkTask::GtoC_Pack(GtoC_Data& src, GtoC_PackedData& dst)
{
    src.x.refresh();
    if (src.x != nullptr)
        dst.x = *src.x;
    else
        dst.x = -1;
}
#endif

#ifdef CHASSIS_BOARD
void BoardLinkTask::GtoC_Unpack(const GtoC_PackedData& src, GtoC_Data& dst)
{
    dst.x = src.x;
}
#endif

#ifdef CHASSIS_BOARD
void BoardLinkTask::CtoG_Pack(CtoG_Data& src, CtoG_PackedData& dst)
{
    src.y.refresh();
    if (src.y != nullptr)
        dst.y = *src.y;
    else
        dst.y = 0.0f;
}
#endif

#ifdef GIMBAL_BOARD
void BoardLinkTask::CtoG_Unpack(const CtoG_PackedData& src, CtoG_Data& dst)
{
    dst.y = src.y;
}
#endif

#pragma endregion

#pragma region BoardLinkTask Implementations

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
    receiver.can_id_base = BOARD_LINK_CtoG_BASE_ID;
    transmitter.can_id_base = BOARD_LINK_GtoC_BASE_ID;

    CtoG_Class::unpack_func = CtoG_Unpack;
    GtoC_Class::pack_func = GtoC_Pack;
#endif

#ifdef CHASSIS_BOARD
    receiver.can_id_base = BOARD_LINK_GtoC_BASE_ID;
    transmitter.can_id_base = BOARD_LINK_CtoG_BASE_ID;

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

BoardLinkTask BoardLinkTask::link;

#pragma endregion

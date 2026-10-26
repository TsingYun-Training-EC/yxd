#if defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD) || defined(ARM_BOARD)

#include "BoardLinkTask.h"

#if defined(GIMBAL_BOARD) || defined(ARM_BOARD)
void BoardLinkTask::GtoC_Pack(GtoC_Data& src, GtoC_PackedData& dst)
{
    dst.stop_state = (uint8_t)src.stop_state;

    dst.x = src.x.refresh().getOrDefault(-1);
}
#endif

#ifdef CHASSIS_BOARD
void BoardLinkTask::GtoC_Unpack(const GtoC_PackedData& src, GtoC_Data& dst)
{
    dst.stop_state = (StopState)src.stop_state;

    dst.x.setExpiry(10);
    dst.x = src.x;
}
#endif

#ifdef CHASSIS_BOARD
void BoardLinkTask::CtoG_Pack(CtoG_Data& src, CtoG_PackedData& dst)
{
    dst.stop_state = (uint8_t)src.stop_state;

    dst.y = src.y.refresh().getOrDefault(0.0f);
}
#endif

#if defined(GIMBAL_BOARD) || defined(ARM_BOARD)
void BoardLinkTask::CtoG_Unpack(const CtoG_PackedData& src, CtoG_Data& dst)
{
    dst.stop_state = (StopState)src.stop_state;

    dst.y = src.y;
}
#endif

#endif  // defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD) || defined(ARM_BOARD)

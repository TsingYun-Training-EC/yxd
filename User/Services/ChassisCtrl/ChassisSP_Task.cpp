#include "ChassisSP_Task.h"

#include <math.h>
#include <string.h>

#include "board_params.h"
#include "chassis_params.h"

namespace
{
    constexpr float kSqrtHalf = 0.70710678118f;
    constexpr float kChassisRotateRadius =
        (CHASSIS_WHEEL_TRACK + CHASSIS_WHEEL_BASE) * 0.5f;

    static CanType_e ToCanType(uint8_t channel)
    {
        switch (channel)
        {
        case 1U: return CAN_TYPE_1;
        case 2U: return CAN_TYPE_2;
        case 3U: return CAN_TYPE_3;
        default: return CAN_TYPE_1;
        }
    }
}//namespace

Chassis_SP Chassis_SP::chassis_sp;



#include "JudgeUtil.h"

#include "Judge.h"

JudgeNormal_SyncData g_judge_normal_sync_data = {.data_valid = false};

JudgeNormal_SyncData UpdateJudgeNormalSyncData()
{
#ifdef JUDGE_NORMAL

    auto robot_status = JudgeRx<judge::RobotStatus>().readDirect();

    if (robot_status.has_value())
    {
        return {
            .data_valid = true,
            .power_gimbal = robot_status->power_management_gimbal_output,
            .power_ammo = robot_status->power_management_shooter_output,
            .power_chassis = robot_status->power_management_chassis_output,
            .robot_id = robot_status->robot_id
        };
    }
    else
    {
        return {.data_valid = false};
    }

#else

    assert(false);

#endif
}

bool GetPowerOutputStatus(PowerType power_type)
{
    if (g_judge_normal_sync_data.data_valid)
    {
        switch (power_type)
        {
            case PowerType::Chassis:
                return g_judge_normal_sync_data.power_chassis;
            case PowerType::Gimbal:
                return g_judge_normal_sync_data.power_gimbal;
            case PowerType::AmmoBooster:
                return g_judge_normal_sync_data.power_ammo;
            default:
                return true;
        }
    }
    else
    {
        return true;
    }
}

uint8_t GetRobotID()
{
    return g_judge_normal_sync_data.data_valid ? g_judge_normal_sync_data.robot_id : 0;
}

TeamColor GetMyTeamColor()
{
    uint8_t id = GetRobotID();
    if (1 <= id && id <= 99)
        return TeamColor::Red;
    else if (101 <= id && id <= 199)
        return TeamColor::Blue;
    else
        return TeamColor::None;
}

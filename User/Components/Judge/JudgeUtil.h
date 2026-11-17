#ifndef JUDGE_UTIL_H
#define JUDGE_UTIL_H

#include <cstdint>
#include <cstring>
#include "Judge_Para.h"

/**
 * @brief 裁判系统常规链路 需要双板同步的常用信息
 */
struct __packed JudgeNormal_SyncData
{
    uint8_t data_valid : 1;
    uint8_t power_gimbal : 1;
    uint8_t power_ammo : 1;
    uint8_t power_chassis : 1;
    uint8_t robot_id : 8;
};

JudgeNormal_SyncData UpdateJudgeNormalSyncData();

/**
 * @brief 判断电源供电情况
 * @param power_type 电源类型
 * @return 该路电源是否有电
 */
bool GetPowerOutputStatus(PowerType power_type);

/**
 * @brief 获取自己的机器人ID
 * @return 机器人ID，无法确定时返回0
 * @brief 请注意处理无效值
 */
uint8_t GetRobotID();

/**
 * @brief 获取自己的队伍颜色
 * @return 自己的队伍颜色，无法确定时返回None
 * @brief 请注意处理无效值
 */
TeamColor GetMyTeamColor();

extern JudgeNormal_SyncData g_judge_normal_sync_data;

#endif  // JUDGE_UTIL_H

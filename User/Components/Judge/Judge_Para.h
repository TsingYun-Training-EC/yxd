#ifndef JUDGE_PARA_H
#define JUDGE_PARA_H

/**
 * @brief 电源类型
 * @details 对应电管四个端口
 */
enum class PowerType
{
    MiniPC = 0,      // MiniPC (常开)
    Chassis = 1,     // 底盘
    Gimbal = 2,      // 云台
    AmmoBooster = 3  // 发射机构
};

/**
 * @brief 裁判系统链路类型
 */
enum class JudgeRouteType
{
    None = 0,
    Normal = 1,       // 常规链路
    Transmission = 2  // 图传链路
};

/**
 * @brief 裁判系统帧类型 (发送/接收)
 */
enum class JudgeFrameType
{
    None = 0,
    Receive = 1,
    Send = 2
};

/**
 * @brief 队伍颜色
 */
enum class TeamColor
{
    None = 0,
    Red = 1,
    Blue = 2
};

#endif  // JUDGE_PARA_H

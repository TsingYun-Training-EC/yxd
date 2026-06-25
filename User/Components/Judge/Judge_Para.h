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

#endif  // JUDGE_PARA_H

#ifndef REMOTE_DATA_H
#define REMOTE_DATA_H

/**
 * @brief 遥控器开关状态
 */
enum class RemoteSwitch
{
    None = 0,  // (未知)
    Low = 1,   // 下
    Mid = 2,   // 中
    High = 3   // 上
};

/**
 * @brief 遥控器数据
 */
struct Remote_Data_t
{
    float joystick_L_X;  // 左摇杆X [-100, 100]
    float joystick_L_Y;  // 左摇杆Y [-100, 100]
    float joystick_R_X;  // 右摇杆X [-100, 100]
    float joystick_R_Y;  // 右摇杆Y [-100, 100]
    RemoteSwitch SA;     // 开关SA
    RemoteSwitch SB;     // 开关SB
    RemoteSwitch SC;     // 开关SC
    RemoteSwitch SD;     // 开关SD
    RemoteSwitch SE;     // 开关SE
    RemoteSwitch SF;     // 开关SF
    RemoteSwitch SG;     // 开关SG
    RemoteSwitch SH;     // 开关SH
    float reserved_1;    // 预留1
    float reserved_2;    // 预留2
    float reserved_3;    // 预留3
    float reserved_4;    // 预留4
};

#endif  // REMOTE_DATA_H

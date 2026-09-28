#ifndef PID_PARA_H
#define PID_PARA_H

/**
 * @brief 微分先行模式选择。
 */
enum Enum_PID_D_First
{
    PID_D_First_DISABLE = 0, /**< 对误差做微分 */
    PID_D_First_ENABLE = 1,  /**< 对测量值做微分 */
};

/**
 * @brief PID参数
 */
struct PID_Para_t
{
    float K_P = 0.0f;                                // 比例系数
    float K_I = 0.0f;                                // 积分系数
    float K_D = 0.0f;                                // 微分系数
    float K_F = 0.0f;                                // 前馈系数
    float I_Out_Max = 0.0f;                          // 积分项输出限幅，0 表示不限制
    float Out_Max = 0.0f;                            // 总输出限幅，0 表示不限制
    float D_T = 0.001f;                              // 控制周期，单位：s
    float Dead_Zone = 0.0f;                          // 死区，小于该误差时视为 0
    float I_Variable_Speed_A = 0.0f;                 // 变速积分阈值 A
    float I_Variable_Speed_B = 0.0f;                 // 变速积分区间 B
    float I_Separate_Threshold = 0.0f;               // 积分分离阈值，0 表示不启用
    Enum_PID_D_First D_First = PID_D_First_DISABLE;  // 微分模式选择

    /**
     * @brief 输出单位是否是intensity(电机原始电流)
     * @attention 仅对电机PID控制的速度环有效
     */
    bool is_intensity_output = false;
};

#endif  // PID_PARA_H

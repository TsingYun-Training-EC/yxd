#ifndef PIDTASK_H
#define PIDTASK_H

#include "Driver_math.h"
#include "PID_Para.h"

/**
 * @file    PIDTask.h
 * @brief   通用 PID 控制器声明文件。
 * @details
 *          推荐使用方式：
 *          1. 调用 Init(...) 完成初始化。
 *          2. 在控制循环中先调用 Set_Target(...)。
 *          3. 再调用 Set_Now(...) 更新当前反馈值。
 *          4. 最后调用 TIM_Adjust_PeriodElapsedCallback() 完成一次 PID 计算。
 *          5. 通过 Get_Out() 获取输出，或通过 Get_Integral_Error() 查看积分状态。
 */

/**
 * @brief 可复用 PID 控制器。
 * @details
 *          1. 所有成员都有默认初始化值。
 *          2. Init() 会自动清空内部状态，避免积分残留。
 *          3. dt、dead zone 等参数会做基础合法性修正。
 *          4. 微分项保留一阶低通滤波，降低高频噪声影响。
 */
class Class_PID
{
public:
    /**
     * @brief 初始化 PID 参数。
     * @param __K_P 比例系数。
     * @param __K_I 积分系数。
     * @param __K_D 微分系数。
     * @param __K_F 前馈系数。
     * @param __I_Out_Max 积分项输出限幅，0 表示不限制。
     * @param __Out_Max 总输出限幅，0 表示不限制。
     * @param __D_T 控制周期，单位：s。
     * @param __Dead_Zone 死区，小于该误差时视为 0。
     * @param __I_Variable_Speed_A 变速积分阈值 A。
     * @param __I_Variable_Speed_B 变速积分区间 B。
     * @param __I_Separate_Threshold 积分分离阈值，0 表示不启用。
     * @param __D_First 微分模式选择。
     * @note
     *          调用本函数后会自动清空内部历史状态和积分状态。
     */
    void Init(float __K_P, float __K_I, float __K_D, float __K_F = 0.0f, float __I_Out_Max = 0.0f, float __Out_Max = 0.0f, float __D_T = 0.001f, float __Dead_Zone = 0.0f, float __I_Variable_Speed_A = 0.0f, float __I_Variable_Speed_B = 0.0f, float __I_Separate_Threshold = 0.0f, Enum_PID_D_First __D_First = PID_D_First_DISABLE);

    /**
     * @brief 修改 PID 参数。
     * @param __K_P 比例系数。
     * @param __K_I 积分系数。
     * @param __K_D 微分系数。
     * @param __K_F 前馈系数。
     * @param __I_Out_Max 积分项输出限幅，0 表示不限制。
     * @param __Out_Max 总输出限幅，0 表示不限制。
     * @param __D_T 控制周期，单位：s。
     * @param __Dead_Zone 死区，小于该误差时视为 0。
     * @param __I_Variable_Speed_A 变速积分阈值 A。
     * @param __I_Variable_Speed_B 变速积分区间 B。
     * @param __I_Separate_Threshold 积分分离阈值，0 表示不启用。
     * @param __D_First 微分模式选择。
     */
    void SetPara(float __K_P, float __K_I, float __K_D, float __K_F = 0.0f, float __I_Out_Max = 0.0f, float __Out_Max = 0.0f, float __D_T = 0.001f, float __Dead_Zone = 0.0f, float __I_Variable_Speed_A = 0.0f, float __I_Variable_Speed_B = 0.0f, float __I_Separate_Threshold = 0.0f, Enum_PID_D_First __D_First = PID_D_First_DISABLE);

    /**
     * @brief 修改 PID 参数。
     * @param para 参数结构体
     */
    void SetPara(const PID_Para_t& para);

    /**
     * @brief 初始化 PID 参数。
     * @param para 参数结构体
     * @note
     *          调用本函数后会自动清空内部历史状态和积分状态。
     */
    void Init(const PID_Para_t& para);

    /**
     * @brief 获取当前积分内部状态。
     * @return 当前积分状态值。
     */
    float Get_Integral_Error();

    /**
     * @brief 获取最近一次 PID 计算输出。
     * @return 当前输出值。
     */
    float Get_Out();

    /**
     * @brief 设置比例系数。
     * @param __K_P 新的比例系数。
     */
    void Set_K_P(float __K_P);

    /**
     * @brief 设置积分系数。
     * @param __K_I 新的积分系数。
     */
    void Set_K_I(float __K_I);

    /**
     * @brief 设置微分系数。
     * @param __K_D 新的微分系数。
     */
    void Set_K_D(float __K_D);

    /**
     * @brief 设置前馈系数。
     * @param __K_F 新的前馈系数。
     */
    void Set_K_F(float __K_F);

    /**
     * @brief 设置积分项限幅。
     * @param __I_Out_Max 积分项输出限幅，0 表示不限制。
     */
    void Set_I_Out_Max(float __I_Out_Max);

    /**
     * @brief 设置总输出限幅。
     * @param __Out_Max 总输出限幅，0 表示不限制。
     */
    void Set_Out_Max(float __Out_Max);

    /**
     * @brief 设置变速积分阈值 A。
     * @param __I_Variable_Speed_A 阈值 A。
     */
    void Set_I_Variable_Speed_A(float __I_Variable_Speed_A);

    /**
     * @brief 设置变速积分区间 B。
     * @param __I_Variable_Speed_B 区间 B。
     */
    void Set_I_Variable_Speed_B(float __I_Variable_Speed_B);

    /**
     * @brief 设置积分分离阈值。
     * @param __I_Separate_Threshold 积分分离阈值，0 表示不启用。
     */
    void Set_I_Separate_Threshold(float __I_Separate_Threshold);

    /**
     * @brief 设置目标值。
     * @param __Target 目标值。
     */
    void Set_Target(float __Target);

    /**
     * @brief 设置当前反馈值。
     * @param __Now 当前反馈值。
     */
    void Set_Now(float __Now);

    /**
     * @brief 设置积分状态。
     * @param __Integral_Error 新的积分状态值。
     * @note
     *          一般用于切换模式、故障恢复或手动清积分。
     */
    void Set_Integral_Error(float __Integral_Error);

    /**
     * @brief 执行一次 PID 更新。
     * @details
     *          推荐在固定周期任务中调用本函数。
     *          在调用前应先使用 Set_Target() 和 Set_Now() 更新输入。
     */
    void TIM_Adjust_PeriodElapsedCallback();

protected:
    /**
     * @brief 计算变速积分比例。
     * @param abs_error 当前误差绝对值。
     * @return 当前应采用的积分比例，范围通常为 [0, 1]。
     */
    float ComputeVariableIntegralRatio(float abs_error) const;

    /**
     * @brief 清空内部状态。
     * @details
     *          用于初始化后复位积分、误差和微分滤波状态。
     */
    void Reset_State();

protected:
    float D_T = 0.001f;                             /**< 控制周期，单位：s */
    float Dead_Zone = 0.0f;                         /**< 死区 */
    Enum_PID_D_First D_First = PID_D_First_DISABLE; /**< 微分先行模式 */

    float Pre_Now = 0.0f;    /**< 上一次反馈值 */
    float Pre_Target = 0.0f; /**< 上一次目标值 */
    float Pre_Out = 0.0f;    /**< 上一次输出值 */
    float Pre_Error = 0.0f;  /**< 上一次误差 */

    float Out = 0.0f; /**< 当前输出 */

    float K_P = 0.0f; /**< 比例系数 */
    float K_I = 0.0f; /**< 积分系数 */
    float K_D = 0.0f; /**< 微分系数 */
    float K_F = 0.0f; /**< 前馈系数 */

    float I_Out_Max = 0.0f; /**< 积分项限幅 */
    float Out_Max = 0.0f;   /**< 总输出限幅 */

    float I_Variable_Speed_A = 0.0f;   /**< 变速积分阈值 A */
    float I_Variable_Speed_B = 0.0f;   /**< 变速积分区间 B */
    float I_Separate_Threshold = 0.0f; /**< 积分分离阈值 */

    float Target = 0.0f; /**< 当前目标值 */
    float Now = 0.0f;    /**< 当前反馈值 */

    float Integral_Error = 0.0f; /**< 积分内部状态 */
    float D_Out_Filtered = 0.0f; /**< 微分项滤波状态 */

    uint64_t last_handle_time_us = UINT64_MAX;  // 上次计算时间
};

#endif  // PIDTASK_H

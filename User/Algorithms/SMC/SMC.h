#ifndef SMC_H
#define SMC_H

#include "SMC_Para.h"

/**
 * @brief 通用滑模控制器
 * @details 使用位置和速度反馈计算控制输出，输出物理含义由用户自行定义。
 */
class SMC
{
public:
    SMC() = default;

    /**
     * @brief 使用参数构造滑模控制器
     */
    SMC(float __C, float __K, float __Target, float __Error_Epsilon, float __Q, float __P,
        float __U_Max, float __J, float __Epsilon, float __D_T = 0.001f,
        float __Boundary_Layer = 0.0f);

    /**
     * @brief 初始化滑模控制器参数
     * @param __C 滑模面系数
     * @param __K 线性趋近项系数
     * @param __Q 误差幂指数分子
     * @param __P 误差幂指数分母
     * @param __U_Max 输出绝对值上限，0 表示不限幅
     * @param __J 被控对象等效惯量或输入增益倒数
     * @param __Epsilon 切换趋近项系数
     * @param __Error_Epsilon 误差正则化阈值
     * @param __D_T 控制周期，单位 s
     * @param __Boundary_Layer 饱和函数边界层，0 表示使用符号函数
     */
    void Init(float __C, float __K, float __Q, float __P, float __U_Max, float __J,
              float __Epsilon, float __Error_Epsilon, float __D_T,
              float __Boundary_Layer = 0.0f);

    void Init(const SMC_Para_t& para);

    /** @brief 修改滑模控制器参数。 */
    void SetPara(float __C, float __K, float __Q, float __P, float __U_Max, float __J,
                 float __Epsilon, float __Error_Epsilon, float __D_T,
                 float __Boundary_Layer = 0.0f);

    void SetPara(const SMC_Para_t& para);

    void Set_Target(float __Target);
    void Set_Now(float __Now);
    void Set_Velocity(float __Velocity);
    /** @brief 设置误差、速度及加速度死区，死区内直接输出零。 */
    void Set_Deadband(float __Error_Deadband, float __Velocity_Deadband,
                      float __Acceleration_Deadband);
    /**
     * @brief 使用外部提供的目标速度和目标加速度执行一次 SMC 计算
     * @param __Target_Velocity 目标角速度或线速度
     * @param __Target_Acceleration 目标角加速度或线加速度
     */
    void TIM_Adjust_PeriodElapsedCallback(float __Target_Velocity, float __Target_Acceleration);
    void TIM_Adjust_PeriodElapsedCallback();
    void SMC_Tick(float angle_now, float angle_vel);
    float Get_Out() const;
    void Reset_State();
    /** @brief 重置参考轨迹历史，避免控制模式切换产生导数尖峰。 */
    void Reset_Reference(float __Target, float __Target_Velocity = 0.0f);

private:
    float C = 0.0f, K = 0.0f, Q = 0.0f, P = 0.0f;
    float U_Max = 0.0f, J = 0.0f, Epsilon = 0.0f;
    float Error_Epsilon = 0.0f, D_T = 0.0f, Boundary_Layer = 0.0f;
    float Error_Deadband = 0.0f, Velocity_Deadband = 0.0f, Acceleration_Deadband = 0.0f;
    float Target = 0.0f, Now = 0.0f, Velocity = 0.0f, Out = 0.0f;
    float Pre_Target = 0.0f, Pre_Target_Dot = 0.0f;
    float K_Acc = 0.0f;

    static float Sign(float value);
    static float SignedPower(float value, float exponent);
    float Saturation(float value) const;
};

#endif  // SMC_H

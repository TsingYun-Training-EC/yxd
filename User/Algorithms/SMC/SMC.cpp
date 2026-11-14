#include "SMC.h"

#include <cmath>

#include "Driver_math.h"

SMC::SMC(float __C, float __K, float __Target, float __Error_Epsilon, float __Q, float __P,
         float __U_Max, float __J, float __Epsilon, float __D_T, float __Boundary_Layer)
    : Target(__Target)
{
    Init(__C, __K, __Q, __P, __U_Max, __J, __Epsilon, __Error_Epsilon, __D_T,
         __Boundary_Layer);
    Target = __Target;
    Pre_Target = __Target;
}

void SMC::Init(float __C, float __K, float __Q, float __P, float __U_Max, float __J,
               float __Epsilon, float __Error_Epsilon, float __D_T,
               float __Boundary_Layer)
{
    SetPara(__C, __K, __Q, __P, __U_Max, __J, __Epsilon, __Error_Epsilon, __D_T,
            __Boundary_Layer);
    Reset_State();
}

void SMC::Init(const SMC_Para_t& para)
{
    SetPara(para);
    Reset_State();
}

void SMC::SetPara(float __C, float __K, float __Q, float __P, float __U_Max, float __J,
                  float __Epsilon, float __Error_Epsilon, float __D_T,
                  float __Boundary_Layer)
{
    C = __C;
    K = __K;
    Q = __Q;
    P = __P;
    U_Max = __U_Max;
    J = __J;
    Epsilon = __Epsilon;
    Error_Epsilon = Math_Abs(__Error_Epsilon);
    D_T = __D_T > 0.0f ? __D_T : 0.001f;
    Boundary_Layer = Math_Abs(__Boundary_Layer);
}

void SMC::SetPara(const SMC_Para_t& para)
{
    C = para.c;
    K = para.k;
    Q = para.q;
    P = para.p;
    U_Max = para.u_max;
    J = para.j;
    Epsilon = para.epsilon;
    Error_Epsilon = para.error_epsilon;
    D_T = para.d_t > 0.0f ? para.d_t : 0.001f;
    Boundary_Layer = para.boundary_layer;
    K_Acc = para.k_acc;
}

void SMC::Set_Target(float __Target) { Target = __Target; }
void SMC::Set_Now(float __Now) { Now = __Now; }
void SMC::Set_Velocity(float __Velocity) { Velocity = __Velocity; }

void SMC::Set_Deadband(float __Error_Deadband, float __Velocity_Deadband,
                       float __Acceleration_Deadband)
{
    Error_Deadband = Math_Abs(__Error_Deadband);
    Velocity_Deadband = Math_Abs(__Velocity_Deadband);
    Acceleration_Deadband = Math_Abs(__Acceleration_Deadband);
}

void SMC::TIM_Adjust_PeriodElapsedCallback()
{
    const float target_dot = (Target - Pre_Target) / D_T;
    const float target_ddot = (target_dot - Pre_Target_Dot) / D_T;
    TIM_Adjust_PeriodElapsedCallback(target_dot, target_ddot);
}

void SMC::TIM_Adjust_PeriodElapsedCallback(float target_dot, float target_ddot)
{
    if (P == 0.0f || D_T <= 0.0f)
    {
        Out = 0.0f;
        return;
    }

    const float exponent = Q / P;
    const float error = Now - Target;
    const float error_dot = Velocity - target_dot;

    // 位置、速度和参考加速度均足够小时直接停止输出，
    // 避免 IMU 角速度噪声在目标附近被高增益 K 放大成高频抖振。
    if (Math_Abs(error) <= Error_Deadband && Math_Abs(error_dot) <= Velocity_Deadband &&
        Math_Abs(target_ddot) <= Acceleration_Deadband)
    {
        Out = 0.0f;
        Pre_Target = Target;
        Pre_Target_Dot = target_dot;
        return;
    }
    const float sliding_surface = error_dot + C * SignedPower(error, exponent);

    constexpr float MIN_ERROR_EPSILON = 1e-6f;
    const float error_epsilon = Error_Epsilon > MIN_ERROR_EPSILON ? Error_Epsilon : MIN_ERROR_EPSILON;
    const float error_magnitude = std::fmax(Math_Abs(error), error_epsilon);
    const float sliding_surface_dot = -Epsilon * Saturation(sliding_surface) - K * sliding_surface;
    const float nonlinear_term = C * exponent * std::pow(error_magnitude, exponent - 1.0f) * error_dot;

    Out = J * (sliding_surface_dot - nonlinear_term);
    Out += target_ddot * K_Acc;
    if (U_Max > 0.0f)
        Math_Constrain(&Out, -U_Max, U_Max);

    Pre_Target = Target;
    Pre_Target_Dot = target_dot;
}

void SMC::SMC_Tick(float angle_now, float angle_vel)
{
    Set_Now(angle_now);
    Set_Velocity(angle_vel);
    TIM_Adjust_PeriodElapsedCallback();
}

float SMC::Get_Out() const { return Out; }

void SMC::Reset_State()
{
    Target = 0.0f;
    Now = 0.0f;
    Velocity = 0.0f;
    Out = 0.0f;
    Pre_Target = 0.0f;
    Pre_Target_Dot = 0.0f;
}

void SMC::Reset_Reference(float __Target, float __Target_Velocity)
{
    Target = __Target;
    Pre_Target = __Target;
    Pre_Target_Dot = __Target_Velocity;
    Out = 0.0f;
}

float SMC::Sign(float value)
{
    if (value > 0.0f)
        return 1.0f;
    if (value < 0.0f)
        return -1.0f;
    return 0.0f;
}

float SMC::SignedPower(float value, float exponent)
{
    const float magnitude = std::pow(Math_Abs(value), exponent);
    return value < 0.0f ? -magnitude : magnitude;
}

float SMC::Saturation(float value) const
{
    if (Boundary_Layer == 0.0f)
        return Sign(value);

    float result = value / Boundary_Layer;
    Math_Constrain(&result, -1.0f, 1.0f);
    return result;
}

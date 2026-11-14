#include "PIDTask.h"

#include "PreciseTime.h"

void Class_PID::Init(float __K_P,
                     float __K_I,
                     float __K_D,
                     float __K_F,
                     float __I_Out_Max,
                     float __Out_Max,
                     float __D_T,
                     float __Dead_Zone,
                     float __I_Variable_Speed_A,
                     float __I_Variable_Speed_B,
                     float __I_Separate_Threshold,
                     Enum_PID_D_First __D_First)
{
    SetPara(__K_P, __K_I, __K_D, __K_F, __I_Out_Max, __Out_Max, __D_T, __Dead_Zone, __I_Variable_Speed_A, __I_Variable_Speed_B, __I_Separate_Threshold, __D_First);

    Reset_State();
}

void Class_PID::SetPara(float __K_P,
                     float __K_I,
                     float __K_D,
                     float __K_F,
                     float __I_Out_Max,
                     float __Out_Max,
                     float __D_T,
                     float __Dead_Zone,
                     float __I_Variable_Speed_A,
                     float __I_Variable_Speed_B,
                     float __I_Separate_Threshold,
                     Enum_PID_D_First __D_First)
{
    K_P = __K_P;
    K_I = __K_I;
    K_D = __K_D;
    K_F = __K_F;
    I_Out_Max = __I_Out_Max;
    Out_Max = __Out_Max;
    D_T = (__D_T > 0.0f) ? __D_T : 0.001f;
    Dead_Zone = (__Dead_Zone > 0.0f) ? __Dead_Zone : 0.0f;
    I_Variable_Speed_A = __I_Variable_Speed_A;
    I_Variable_Speed_B = __I_Variable_Speed_B;
    I_Separate_Threshold = __I_Separate_Threshold;
    D_First = __D_First;
}

void Class_PID::SetPara(const PID_Para_t& para)
{
    SetPara(para.K_P, para.K_I, para.K_D, para.K_F, para.I_Out_Max, para.Out_Max, para.D_T, para.Dead_Zone, para.I_Variable_Speed_A, para.I_Variable_Speed_B, para.I_Separate_Threshold, para.D_First);
}

void Class_PID::Init(const PID_Para_t& para)
{
    SetPara(para);

    Reset_State();
}

float Class_PID::Get_Integral_Error()
{
    return Integral_Error;
}

float Class_PID::Get_Out()
{
    return Out;
}

void Class_PID::Set_K_P(float __K_P)
{
    K_P = __K_P;
}

void Class_PID::Set_K_I(float __K_I)
{
    K_I = __K_I;
}

void Class_PID::Set_K_D(float __K_D)
{
    K_D = __K_D;
}

void Class_PID::Set_K_F(float __K_F)
{
    K_F = __K_F;
}

void Class_PID::Set_I_Out_Max(float __I_Out_Max)
{
    I_Out_Max = __I_Out_Max;
}

void Class_PID::Set_Out_Max(float __Out_Max)
{
    Out_Max = __Out_Max;
}

void Class_PID::Set_I_Variable_Speed_A(float __I_Variable_Speed_A)
{
    I_Variable_Speed_A = __I_Variable_Speed_A;
}

void Class_PID::Set_I_Variable_Speed_B(float __I_Variable_Speed_B)
{
    I_Variable_Speed_B = __I_Variable_Speed_B;
}

void Class_PID::Set_I_Separate_Threshold(float __I_Separate_Threshold)
{
    I_Separate_Threshold = __I_Separate_Threshold;
}

void Class_PID::Set_Target(float __Target)
{
    Target = __Target;
}

void Class_PID::Set_Now(float __Now)
{
    Now = __Now;
}

void Class_PID::Set_Integral_Error(float __Integral_Error)
{
    Integral_Error = __Integral_Error;
}

void Class_PID::Reset_State()
{
    Pre_Now = 0.0f;
    Pre_Target = 0.0f;
    Pre_Out = 0.0f;
    Pre_Error = 0.0f;
    Target = 0.0f;
    Now = 0.0f;
    Out = 0.0f;
    Integral_Error = 0.0f;
    D_Out_Filtered = 0.0f;
}

float Class_PID::ComputeVariableIntegralRatio(float abs_error) const
{
    if ((I_Variable_Speed_A == 0.0f) && (I_Variable_Speed_B == 0.0f))
    {
        return 1.0f;
    }

    if (abs_error <= I_Variable_Speed_A)
    {
        return 1.0f;
    }

    if (I_Variable_Speed_B <= 0.0f)
    {
        return 0.0f;
    }

    if (abs_error < (I_Variable_Speed_A + I_Variable_Speed_B))
    {
        return 1.0f - (abs_error - I_Variable_Speed_A) / I_Variable_Speed_B;
    }

    return 0.0f;
}

void Class_PID::TIM_Adjust_PeriodElapsedCallback()
{
    // 自动计算dt
    uint64_t now_time_us = PreciseTime_Us();
    if (last_handle_time_us != UINT64_MAX)
        D_T = (now_time_us - last_handle_time_us) * 1e-6f;
    else
        D_T = 1e-3f;
    last_handle_time_us = now_time_us;

    float p_out = 0.0f;
    float i_out = 0.0f;
    float d_out_raw = 0.0f;
    float f_out = 0.0f;

    float error = Target - Now;
    float abs_error = Math_Abs(error);

    if (abs_error < Dead_Zone)
    {
        error = 0.0f;
        abs_error = 0.0f;
    }

    p_out = K_P * error;

    if (K_I != 0.0f)
    {
        const float speed_ratio = ComputeVariableIntegralRatio(abs_error);
        const bool integral_enabled =
            (I_Separate_Threshold == 0.0f) || (abs_error < I_Separate_Threshold);

        if (integral_enabled)
        {
            Integral_Error += speed_ratio * D_T * error;
            i_out = K_I * Integral_Error;

            if (I_Out_Max != 0.0f)
            {
                Math_Constrain(&i_out, -I_Out_Max, I_Out_Max);
                Integral_Error = i_out / K_I;
            }
        }
    }

    if (K_D != 0.0f)
    {
        if (D_First == PID_D_First_ENABLE)
        {
            d_out_raw = K_D * (Pre_Now - Now) / D_T;
        }
        else
        {
            d_out_raw = K_D * (error - Pre_Error) / D_T;
        }
    }

    constexpr float kDFilterAlpha = 0.3f;
    D_Out_Filtered = kDFilterAlpha * d_out_raw + (1.0f - kDFilterAlpha) * D_Out_Filtered;

    f_out = (Target - Pre_Target) * K_F;

    Out = p_out + i_out + D_Out_Filtered + f_out;

    if (Out_Max != 0.0f)
    {
        Math_Constrain(&Out, -Out_Max, Out_Max);
    }

    Pre_Now = Now;
    Pre_Target = Target;
    Pre_Out = Out;
    Pre_Error = error;
}

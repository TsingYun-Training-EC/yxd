#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include "Motor_Data.h"
#include "Motor_Para.h"
#include "PIDTask.h"
#include "Debug_Config.h"
#include <cassert>

/**
 * @brief 电机PID控制
 * @tparam TDriver 电机驱动类型
 */
template<typename TDriver>
class PID_Controller
{
public:
    using Para_t = PID_Controller_Para_t;      // 控制参数类型
    using Target_t = PID_Controller_Target_t;  // 控制目标类型

    /**
     * @brief 控制模式 (传递给驱动层)
     * @details 0表示算法层只给出输出力矩(通过driver->SetIntensity())，对所有驱动器类型生效。
     * @details 需使用其他控制模式时，请修改此值。具体含义由驱动层定义。
     */
    static constexpr uint32_t CONTROL_TYPE = MOTOR_INTENSITY_CONTROL;

public:
    PID_Controller_Target_t target{};  // 控制目标
    Motor_Feedback_t feedback{};       // 反馈 (Motor类通过该成员传入反馈值)

private:
    TDriver* driver = nullptr;  // 电机驱动对象指针
    Motor_Trait_t motor_trait{};

    PID_Controller_Para_t para;  // PID控制参数
    Class_PID speed_pid{};       // 速度环PID
    Class_PID angle_pid{};       // 角度环PID

    bool last_enable_angle_loop = false;

public:
    /**
     * @brief 初始化控制器
     * @param driver 驱动层对象
     * @param para 控制参数
     * @param motor_trait 电机特性参数
     */
    void Init(TDriver* driver, const PID_Controller_Para_t& para, const Motor_Trait_t& motor_trait)
    {
        this->driver = driver;
        this->para = para;
        this->motor_trait = motor_trait;

        speed_pid.Init(para.speed_pid);
        angle_pid.Init(para.angle_pid);

#ifdef USE_STRICT_CHECK
        StrictParaCheck();
#endif
    }

    void RefreshPara(const PID_Controller_Para_t& para)
    {
        this->para = para;

        speed_pid.SetPara(para.speed_pid);
        angle_pid.SetPara(para.angle_pid);

#ifdef USE_STRICT_CHECK
        StrictParaCheck();
#endif
    }

    /**
     * @brief 进行控制计算
     * @details 电机正常工作时，会在Task上下文中定期调用
     * @details 参数为当前时间
     */
    void Service(uint32_t)
    {
        // 防抽搐: 开启角度环瞬间，将目标位置与当前实际位置对齐
        if (target.enable_angle_loop && !last_enable_angle_loop)
        {
            target.angle = feedback.angle;
            angle_pid.Set_Integral_Error(0.0f);
        }
        last_enable_angle_loop = target.enable_angle_loop;

        // 角度环
        float target_speed_use;
        if (target.enable_angle_loop)
        {
            angle_pid.Set_Target(target.angle);
            angle_pid.Set_Now(feedback.angle);
            angle_pid.TIM_Adjust_PeriodElapsedCallback();
            target_speed_use = angle_pid.Get_Out();
        }
        else
        {
            target_speed_use = target.speed;
        }

        // 转速前馈
        target_speed_use += target.speed_ff;

        // 速度环
        speed_pid.Set_Target(target_speed_use);
        speed_pid.Set_Now(feedback.speed);
        speed_pid.TIM_Adjust_PeriodElapsedCallback();
        float torque_out = speed_pid.Get_Out();
        if (para.speed_pid.is_intensity_output)
            torque_out *= motor_trait.torque_const;

        // 力矩前馈
        torque_out += target.torque_ff;

        // 将输出力矩传递给驱动层
        driver->SetIntensity(torque_out / motor_trait.torque_const);
    }

    /**
     * @brief 重置控制算法
     * @details 在电机掉线后重新上线时调用
     * @details 重置控制状态(积分值等)，不重置控制参数/控制目标
     */
    void Reset()
    {
        // 清空积分值
        speed_pid.Set_Integral_Error(0.0f);
        angle_pid.Set_Integral_Error(0.0f);
    }

private:
    /**
     * @brief 严格参数检查
     */
    void StrictParaCheck() const
    {
        // 速度环输出上限不应超过电机最大输出力矩/电流
        if (para.speed_pid.is_intensity_output)
            assert(para.speed_pid.Out_Max <= motor_trait.intensity_limit);
        else
            assert(para.speed_pid.Out_Max <= motor_trait.torque_limit);
    }
};

#endif  // PID_CONTROLLER_H

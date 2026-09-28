#ifndef SMC_CONTROLLER_H
#define SMC_CONTROLLER_H

#include <cassert>
#include <cstdint>
#include "Motor_Data.h"
#include "Motor_Para.h"
#include "SMC.h"

/**
 * @brief 电机SMC控制器
 * @tparam TDriver 电机驱动器类型
 */
template<typename TDriver>
class SMC_Controller
{
public:
    using Para_t = SMC_Controller_Para_t;
    using Target_t = SMC_Controller_Target_t;

    static constexpr uint32_t CONTROL_TYPE = MOTOR_INTENSITY_CONTROL;

public:
    Target_t target{};
    Motor_Feedback_t feedback{};

private:
    TDriver* driver = nullptr;
    Motor_Trait_t motor_trait{};
    SMC smc{};
    Para_t para{};
    bool last_enable_angle_loop = false;

public:
    /**
     * @brief 初始化电机滑模控制器
     */
    void Init(TDriver* driver, const Para_t& para, const Motor_Trait_t& motor_trait)
    {
        assert(driver != nullptr);
        assert(motor_trait.torque_const > 0.0f);

        this->driver = driver;
        this->para = para;
        this->motor_trait = motor_trait;
        smc.Init(para);
        last_enable_angle_loop = false;
    }

    /**
     * @brief 运行时刷新参数
     */
    void RefreshPara(const Para_t& para)
    {
        this->para = para;
        smc.SetPara(para);
    }

    /**
     * @brief 执行一次滑模控制
     * @param now_ms 当前时间戳；SMC 参数中的 d_t 决定计算周期
     */
    void Service(uint32_t now_ms)
    {
        (void)now_ms;
        assert(driver != nullptr);

        if (target.enable_angle_loop && !last_enable_angle_loop)
        {
            target.angle = feedback.angle;
            smc.Reset_State();
        }
        last_enable_angle_loop = target.enable_angle_loop;

        smc.Set_Target(target.enable_angle_loop ? target.angle : feedback.angle);
        smc.Set_Now(feedback.angle);
        smc.Set_Velocity(feedback.speed * 6.0f);  // rpm -> deg/s
        if (target.use_target_vel_acc)
            smc.TIM_Adjust_PeriodElapsedCallback(target.speed * 6.0f, target.acc);
        else
            smc.TIM_Adjust_PeriodElapsedCallback();

        float intensity_out = smc.Get_Out();
        intensity_out += target.torque_ff / motor_trait.torque_const;

        driver->SetIntensity(intensity_out);
    }

    /**
     * @brief 清除滑模控制器状态
     */
    void Reset()
    {
        smc.Reset_State();
    }
};

#endif  // SMC_CONTROLLER_H

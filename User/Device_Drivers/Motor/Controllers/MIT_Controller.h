#ifndef MIT_CONTROLLER_H
#define MIT_CONTROLLER_H

#include "DM_Motor_Driver.h"
#include "Motor_Data.h"
#include "Debug_Config.h"
#include <cassert>

/**
 * @brief 电机MIT控制
 * @tparam TDriver 电机驱动类型
 */
template<typename TDriver>
class MIT_Controller
{
public:
    using Para_t = MIT_Controller_Para_t;
    using Target_t = MIT_Controller_Target_t;

    static constexpr uint32_t CONTROL_TYPE = MOTOR_INTENSITY_CONTROL;

public:
    MIT_Controller_Target_t target{};
    Motor_Feedback_t feedback{};

private:
    TDriver* driver = nullptr;
    Motor_Trait_t motor_trait{};
    MIT_Controller_Para_t para{};

public:
    void Init(TDriver* driver, const MIT_Controller_Para_t& para, const Motor_Trait_t& motor_trait)
    {
        this->driver = driver;
        this->para = para;
        this->motor_trait = motor_trait;

#ifdef USE_STRICT_CHECK
        StrictParaCheck();
#endif
    }

    void RefreshPara(const MIT_Controller_Para_t& para)
    {
        this->para = para;

#ifdef USE_STRICT_CHECK
        StrictParaCheck();
#endif
    }

    void Service(uint32_t)
    {
        float torque_out = para.kp * (target.angle - feedback.angle) + para.kd * (target.speed - feedback.speed) + target.torque_ff;
        driver->SetIntensity(torque_out / motor_trait.torque_const);
    }

    static void Reset()
    {
    }

private:
    void StrictParaCheck() const
    {
        // MIT模式下，kp不为0，kd为0时，易引发震荡
        assert(!(para.kp != 0.0f && para.kd == 0.0f));
    }
};

/**
 * @brief 电机MIT控制 (DM电机特化版)
 * @details 利用DM电机内置的MIT控制器
 */
template<>
class MIT_Controller<DM_Motor_Driver>
{
public:
    using Para_t = MIT_Controller_Para_t;
    using Target_t = MIT_Controller_Target_t;

    static constexpr uint32_t CONTROL_TYPE = (uint32_t)DM_Motor_Mode::MIT;

public:
    MIT_Controller_Target_t target{};
    Motor_Feedback_t feedback{};

private:
    DM_Motor_Driver* driver = nullptr;
    Motor_Trait_t motor_trait{};
    MIT_Controller_Para_t para{};

public:
    void Init(DM_Motor_Driver* driver, const MIT_Controller_Para_t& para, const Motor_Trait_t& motor_trait)
    {
        this->driver = driver;
        this->para = para;
        this->motor_trait = motor_trait;

#ifdef USE_STRICT_CHECK
        StrictParaCheck();
#endif
    }

    void RefreshPara(const MIT_Controller_Para_t& para)
    {
        this->para = para;

#ifdef USE_STRICT_CHECK
        StrictParaCheck();
#endif
    }

    void Service(uint32_t)
    {
        float R_2 = motor_trait.torque_const * motor_trait.torque_const;

        float dm_kp = para.kp / (2.0f * PI) * 360.0f / R_2;
        float dm_kd = para.kd / (2.0f * PI) * 60.0f / R_2;
        float PMAX = driver->para.PMAX;

        float torque_ff_use = target.torque_ff / motor_trait.torque_const;  // 传给电机的前馈力矩

        float error = target.angle - feedback.angle;
        float error_rad = error / 360.0f * (2.0f * PI);  // deg -> rad

        // 当前电机反馈角度+误差，计算传给电机的目标角度
        // 若发生溢出，则关闭电机KP项，自己利用前馈力矩实现KP项
        float new_pos = driver->pos_rad + error_rad * motor_trait.torque_const;
        bool out_of_bound = new_pos <= -PMAX || new_pos >= PMAX;
        if (out_of_bound)
        {
            torque_ff_use += error * para.kp / motor_trait.torque_const;
            dm_kp = 0.0f;
        }

        float speed_rad_s = target.speed / 60.0f * (2.0f * PI) * motor_trait.torque_const;  // rpm -> rad/s

        // 调用驱动层打包MIT指令
        driver->Pack_MIT(dm_kp, dm_kd, new_pos, speed_rad_s, torque_ff_use);
    }

    static void Reset()
    {
    }

private:
    void StrictParaCheck() const
    {
        // MIT模式下，kp不为0，kd为0时，易引发震荡
        assert(!(para.kp != 0.0f && para.kd == 0.0f));

        // kp与kd进行单位换算后，不应超出电机控制器可接受的范围
        float R_2 = motor_trait.torque_const * motor_trait.torque_const;
        float dm_kp = para.kp / (2.0f * PI) * 360.0f / R_2;
        float dm_kd = para.kd / (2.0f * PI) * 60.0f / R_2;
        assert(dm_kp <= 500.0f);
        assert(dm_kd <= 5.0f);
    }
};

#endif  // MIT_CONTROLLER_H

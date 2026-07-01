#ifndef TORQUE_CONTROLLER_H
#define TORQUE_CONTROLLER_H

#include "Motor_Data.h"
#include "Motor_Para.h"

/**
 * @brief 电机纯力矩控制
 * @tparam TDriver 电机驱动类型
 */
template<typename TDriver>
class Torque_Controller
{
public:
    using Para_t = Torque_Controller_Para_t;
    using Target_t = Torque_Controller_Target_t;

    static constexpr uint32_t CONTROL_TYPE = MOTOR_INTENSITY_CONTROL;

public:
    Torque_Controller_Target_t target{};
    Motor_Feedback_t feedback{};

private:
    TDriver* driver = nullptr;
    Motor_Trait_t motor_trait{};

public:
    void Init(TDriver* driver, Torque_Controller_Para_t, const Motor_Trait_t& motor_trait)
    {
        this->driver = driver;
        this->motor_trait = motor_trait;

        target.torque_const = motor_trait.torque_const;
        target.intensity = 0.0f;
    }

    static void RefreshPara(Torque_Controller_Para_t)
    {
    }

    void Service(uint32_t)
    {
        driver->SetIntensity(target.intensity);
    }

    static void Reset()
    {
    }

    float GetTorqueLimit() const
    {
        return motor_trait.torque_limit;
    }

    float GetIntensityLimit() const
    {
        return motor_trait.intensity_limit;
    }
};

#endif  // TORQUE_CONTROLLER_H

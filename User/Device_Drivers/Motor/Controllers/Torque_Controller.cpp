#include "Torque_Controller.h"

void Torque_Controller_Target_t::SetTorque(float torque)
{
    intensity = torque / torque_const;
}

float Torque_Controller_Target_t::GetTorque() const
{
    return intensity * torque_const;
}

void Torque_Controller_Target_t::SetIntensity(float intensity)
{
    this->intensity = intensity;
}

float Torque_Controller_Target_t::GetIntensity() const
{
    return intensity;
}

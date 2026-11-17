#ifndef SHOOT_FRIC_H
#define SHOOT_FRIC_H

#include "Shoot_Para.h"
#include "Motor_All.h"
#include "Messaging.h"
#include "Task_Para.h"

using ShootFric_Motor = Motor<DJI_Motor_Driver, PID_Controller>;

class ShootFric
{
public:
    ShootFric_Para para{};

    Input<ShootFric_Command> command_in{};

private:
    ShootFric_Motor motors[SHOOT_FRIC_N]{};

    bool last_enabled = false;
    uint32_t shutdown_cd = 1000;

public:
    void Init(const ShootFric_Para& para);

    void Service(uint32_t);

    bool HealthCheck();

    TaskPara GetTaskPara() const;
};

#endif  // SHOOT_FRIC_H

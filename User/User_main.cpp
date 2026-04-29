#include "User_main.h"
#include "TaskManager.h"
#include "Driver_RTT.h"

void User_Main(void)
{
    RTT_Init();

    Power_OUT1_ON;
    Power_OUT2_ON;
    TaskManager_Init();
}

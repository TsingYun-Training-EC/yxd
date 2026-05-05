#include "User_main.h"
#include "TaskManager.h"
#include "Driver_RTT.h"
#include "Logging.h"

void User_Main(void)
{
    RTT_Init();
    Logging_Init();

    Power_OUT1_ON;
    Power_OUT2_ON;
    TaskManager_Init();
}

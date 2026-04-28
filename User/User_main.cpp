#include "User_main.h"

#include "TaskManager.h"
#include "Driver_RTT.h"

void User_Main(void)
{
    RTT_Init();

    TaskManager_Init();
}

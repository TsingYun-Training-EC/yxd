#include "User_main.h"
#include "TaskManager.h"
void User_Main(void)
{
    Power_OUT1_ON;
    Power_OUT2_ON;
    TaskManager_Init();
}

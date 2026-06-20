#include "Tasks.h"

#include "TaskManager.h"
#include "TestingFunction.h"
#include "IMU_CH.h"

#pragma region Task Instances

/*
 * 在这里定义任务对象
 */

IMU_CH imu{};

void User_TaskInstance_Init()
{
    /*
     * 在这里:
     *   初始化任务
     *   将任务添加到任务管理器 - AddTask(任务对象, "任务名称")
     */

    imu.uart_id = 10;
    imu.Init();
    AddTask(imu, "IMUTask");
}

#pragma endregion

#pragma region Messaging

/*
 * 在这里定义话题
 */

Topic<IMU_Data_t> imu_topic;

void User_Messaging_Init()
{
    /*
     * 在这里定义任务间通信关系
     * 绑定话题/输入/输出
     * 输出 >> 话题 >> 输入1 >> 输入2 >> ...
     */

    imu.imu_data_out >> imu_topic;
}

#pragma endregion

void UserTasks_Init()
{
    User_TaskInstance_Init();
    User_Messaging_Init();

    TestingFunction_Init();
}

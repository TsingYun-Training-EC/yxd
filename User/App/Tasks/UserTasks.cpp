#include "Tasks.h"

#include <cstdint>

#include "BMI088.h"
#include "MotorTest.h"
#include "TaskManager.h"
#include "TestingFunction.h"
#include "spi.h"

#pragma region Task Instances

/*
 * 在这里定义任务对象
 */

BMI088 imu{};

MotorTest motor_test{};  // 电机闭环测试 (培训作业)

void User_TaskInstance_Init()
{
    /*
     * 在这里:
     *   初始化任务
     *   将任务添加到任务管理器 - AddTask(任务对象, "任务名称")
     */

    imu.spi_handle = &hspi2;
    imu.accel_cs_port = GPIOC;
    imu.accel_cs_pin = GPIO_PIN_0;
    imu.gyro_cs_port = GPIOC;
    imu.gyro_cs_pin = GPIO_PIN_3;
    imu.Init();
    AddTask(imu, "IMUTask");

    // 电机闭环测试: 参数见 MotorTest_Para.h
    motor_test.Init(MOTOR_TEST_PARA);
    AddTask(motor_test, "MotorTestTask");
}

#pragma endregion

#pragma region Messaging

void User_Messaging_Init()
{
    /*
     * 在这里定义任务间通信关系
     * 绑定话题/输入/输出
     * 输出 >> 话题 >> 输入1 >> 输入2 >> ...
     */

}

#pragma endregion

void UserTasks_Init()
{
    User_TaskInstance_Init();
    User_Messaging_Init();

    TestingFunction_Init();
}

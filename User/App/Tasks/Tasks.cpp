#include "TaskUtility.h"

#include "CANTask.h"
#include "TaskManager.h"
#include "elog.h"
#include "MotorTask_DJI.h"
#include "IMU_CH.h"
#include "Remote.h"
#include "BoardLinkTask.h"

#pragma region System Tasks

/**
 * @brief CAN总线任务 服务函数
 */
void CanTask_Service(uint32_t)
{
    Motor_DJI::Service_MotorControl();
    CAN_Service(0);
}

/**
 * @brief 初始化系统任务
 */
void SystemTasks_Init()
{
    HealthMonitor::monitor.Init();

    CAN_Init();

    Motor_DJI::Static_Init();

    constexpr TaskPara CanTask_para = {.period_ms = 1, .stack_words = 512, .priority = kPriorityFeedbackBus};
    static FuncTask CanTask{CanTask_Service, "CanTask", CanTask_para};

    constexpr TaskPara HealthTask_para = {.period_ms = 10, .stack_words = 512, .priority = kPriorityMonitor};
    static ClassTask HealthTask{&HealthMonitor::monitor, "HealthTask", HealthTask_para};

    CanTask.Create();
    HealthTask.Create();
}

#pragma endregion

#pragma region Device Tasks

Topic<IMU_Data_t> imu_topic{};
Input<IMU_Data_t> imu_in{};

Topic<Remote_Data_t> remote_topic{};
Input<Remote_Data_t> remote_in{};

Topic<int> x_topic;
Output<int> x_out;
Input<int> x_in;

void TestTaskService(uint32_t now_ms)
{
    imu_in.refresh();

    if (imu_in.available())
    {
        IMU_Data_t imu_data = *imu_in;
        float p = imu_data.pitch;
    }

    remote_in.refresh();
    if (remote_in.available())
    {
        Remote_Data_t remote_data = *remote_in;
        float x = remote_data.joystick_L_X;
    }

#ifdef GIMBAL_BOARD
    x_out.write(0x12345678);
#endif

#ifdef CHASSIS_BOARD
    if (x_in.refresh().available())
    {
        int x = *x_in;
        int x2 = x;
    }
#endif
}

/**
 * @brief 初始化设备驱动任务
 */
void DeviceTasks_Init()
{
    static IMU_CH imu{};
    imu.uart_id = 10;
    imu.Init();

    constexpr TaskPara IMUTask_para = {.period_ms = 1, .stack_words = 512, .priority = kPriorityHardRealtime};
    static ClassTask IMUTask{&imu, "IMUTask", IMUTask_para};
    IMUTask.Create();

    constexpr TaskPara TestTask_para = {.period_ms = 1, .stack_words = 512, .priority = kPriorityMonitor};
    static FuncTask TestTask{TestTaskService, "TestTask", TestTask_para};
    TestTask.Create();

    imu.imu_data_out >> imu_topic >> imu_in;

    static Remote remote{};
    remote.uart_id = 5;
    remote.Init();

    constexpr TaskPara RemoteTask_para = {.period_ms = 5, .stack_words = 512, .priority = kPriorityHardRealtime};
    static ClassTask RemoteTask{&remote, "RemoteTask", RemoteTask_para};
    RemoteTask.Create();

    remote.remote_data_out >> remote_topic >> remote_in;

    auto& bl_task = BoardLinkTask::link;
    bl_task.can_type = CAN_TYPE_1;
    bl_task.GtoC_id_base = 0x01;
    bl_task.CtoG_id_base = 0x10;
    bl_task.Init();
    constexpr TaskPara BLTask_para = {.period_ms = 1, .stack_words = 512, .priority = kPriorityHardRealtime};
    static ClassTask BLTask{&bl_task, "BoardLinkTask", BLTask_para};
    BLTask.Create();

#ifdef GIMBAL_BOARD
    x_out >> x_topic >> bl_task.GtoC.x;
#endif

#ifdef CHASSIS_BOARD
    bl_task.GtoC.x >> x_topic >> x_in;
#endif
}

#pragma endregion

#pragma region App Tasks

/**
 * @brief 初始化应用层任务
 */
void AppTasks_Init()
{
}

#pragma endregion

/**
 * @brief 初始化所有任务
 */
void Tasks_Init()
{
    elog_info("System", "Task initialization begin");

    SystemTasks_Init();
    DeviceTasks_Init();
    AppTasks_Init();

    elog_info("System", "Task initialization complete");
}

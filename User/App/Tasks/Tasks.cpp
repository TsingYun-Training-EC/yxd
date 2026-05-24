#include "TaskUtility.h"

#include "CANTask.h"
#include "TaskManager.h"
#include "elog.h"
#include "BoardLinkTask.h"
#include "Motor_All.h"

#pragma region System Tasks

/**
 * @brief CAN总线任务 服务函数
 */
void CanTask_Service(uint32_t)
{
    DJI_Motor_Driver::Static_Service();
    DM_Motor_Driver::Static_Service();

    CAN_Service(0);
}

/**
 * @brief 初始化系统任务
 */
void SystemTasks_Init()
{
    HealthMonitor::monitor.Init();

    CAN_Init();

    DJI_Motor_Driver::Static_Init();
    DM_Motor_Driver::Static_Init();

    constexpr TaskPara CanTask_para = {.period_ms = 1, .stack_words = 512, .priority = kPriorityFeedbackBus};
    static FuncTask CanTask{CanTask_Service, "CanTask", CanTask_para};

    constexpr TaskPara HealthTask_para = {.period_ms = 10, .stack_words = 512, .priority = kPriorityMonitor};
    static ClassTask HealthTask{&HealthMonitor::monitor, "HealthTask", HealthTask_para};

    CanTask.Create();
    HealthTask.Create();
}

#pragma endregion

#pragma region Device Tasks

Motor<DM_Motor_Driver, MIT_Controller> dm_mit_motor{};

void TestTaskService(uint32_t now_ms)
{
    dm_mit_motor.target.angle = std::floor((float)now_ms / 10000.0) * 20.0f;
    dm_mit_motor.Service(now_ms);
}

/**
 * @brief 初始化设备驱动任务
 */
void DeviceTasks_Init()
{
    DM_Motor_Para_t dm_motor_para = {
        .can_type = CAN_TYPE_1,
        .can_id = 0x01,
        .master_id = 0x00,
        .PMAX = 12.5664,
        .VMAX = 10.0,
        .TMAX = 28.0
    };
    Motor_Para_t motor_para = {
        .reverse = false,
        .encoder_zero_pos = 0,
        .reduction_rate = 1,
        .use_ext_speed_feedback = false,
        .use_ext_angle_feedback = false
    };
    MIT_Controller_Para_t mit_para = MIT_Para_From_DM(1.0, 1.0);

    dm_mit_motor.Init(dm_motor_para, motor_para, mit_para, "TestMotor");

    dm_mit_motor.target.angle = 0;

    constexpr TaskPara TestTask_para = {.period_ms = 1, .stack_words = 512, .priority = kPriorityMonitor};
    static FuncTask TestTask{TestTaskService, "TestTask", TestTask_para};
    TestTask.Create();

    g_motor_enable_flag.store(true, std::memory_order_acq_rel);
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

#ifndef MOTOR_TEST_H
#define MOTOR_TEST_H

#include <cstdint>

#include "Motor_All.h"
#include "MotorTest_Config.h"
#include "MotorTest_Para.h"
#include "Task_Para.h"

/**
 * @file MotorTest.h
 * @brief 单电机正弦跟踪测试 (培训作业: 电控框架 + 电机闭环控制)
 * @details 用一台电机跟踪"振幅 30°、周期 3s"的正弦目标，算法可选双环 PID / SMC
 * @details 模式由 MOTOR_TEST_MODE 编译期选择，见 MotorTest_Config.h
 */

#if MOTOR_TEST_MODE == MOTOR_TEST_MODE_PID_6020
using MotorTestMotor = Motor<DJI_Motor_Driver, PID_Controller>;
#elif MOTOR_TEST_MODE == MOTOR_TEST_MODE_PID_4340
using MotorTestMotor = Motor<DM_Motor_Driver, PID_Controller>;
#elif MOTOR_TEST_MODE == MOTOR_TEST_MODE_SMC_4340
using MotorTestMotor = Motor<DM_Motor_Driver, SMC_Controller>;
#else
using MotorTestMotor = Motor<DJI_Motor_Driver, SMC_Controller>;
#endif

/**
 * @brief 电机正弦跟踪测试任务
 */
class MotorTest
{
public:
    MotorTestMotor motor{};  // 电机对象 (驱动 + 控制算法)

    MotorTest_Para para{};  // 参数

    const char* name = "TestMotor";  // 电机名称 (用于日志/调试指令)

private:
    bool test_started = false;      // 是否已开始本次测试
    uint32_t start_time_ms = 0;     // 本次测试的起始时刻
    float center_angle_deg = 0.0f;  // 正弦中心 (取起振时的实际角度)

public:
    /**
     * @brief 初始化任务
     * @param para 参数
     * @note 上下文: 初始化
     */
    void Init(const MotorTest_Para& para);

    /**
     * @brief 服务函数 (主循环)
     * @param now_ms 当前时间 (ms)
     * @note 上下文: RTOS任务
     */
    void Service(uint32_t now_ms);

    /**
     * @brief 自检
     * @return 是否正常
     * @note 上下文: RTOS任务 (低频)
     */
    bool HealthCheck();

    /**
     * @brief 获取任务参数
     * @return 任务参数
     */
    static TaskPara GetTaskPara();

private:
    /**
     * @brief 开始一次测试 (以当前角度为中心)
     * @param now_ms 当前时间 (ms)
     */
    void Start_Test(uint32_t now_ms);

    /**
     * @brief 计算正弦参考轨迹
     * @param now_ms 当前时间 (ms)
     * @param ref 目标角度 (deg)
     * @param speed 目标角速度 (deg/s)
     * @param acc 目标角加速度 (deg/s²)
     */
    void Compute_Reference(uint32_t now_ms, float* ref, float* speed, float* acc) const;

    /**
     * @brief 把参考轨迹写入电机控制目标 (角度/速度/加速度前馈)
     * @param ref 目标角度 (deg)
     * @param speed 目标角速度 (deg/s)
     * @param acc 目标角加速度 (deg/s²)
     */
    void Set_Target(float ref, float speed, float acc);
};

#endif  // MOTOR_TEST_H

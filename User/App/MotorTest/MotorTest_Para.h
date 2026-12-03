#ifndef MOTOR_TEST_PARA_H
#define MOTOR_TEST_PARA_H

#include "Motor_Para.h"
#include "MotorTest_Config.h"

/**
 * @file MotorTest_Para.h
 * @brief 电机闭环测试的参数定义与参数实例
 * @details 参数按 MOTOR_TEST_MODE 编译期选择；调参只改本文件。
 */

#if MOTOR_TEST_MODE == MOTOR_TEST_MODE_PID_6020 || MOTOR_TEST_MODE == MOTOR_TEST_MODE_SMC_6020
using MotorTest_DriverPara = DJI_Motor_Para_t;  // 6020：大疆驱动
#else
using MotorTest_DriverPara = DM_Motor_Para_t;  // 4340：达妙驱动
#endif

#if MOTOR_TEST_MODE == MOTOR_TEST_MODE_SMC_4340 || MOTOR_TEST_MODE == MOTOR_TEST_MODE_SMC_6020
using MotorTest_CtrlPara = SMC_Controller_Para_t;  // 滑模控制
#else
using MotorTest_CtrlPara = PID_Controller_Para_t;  // 双环 PID
#endif

/**
 * @brief 电机测试参数
 */
struct MotorTest_Para
{
    MotorTest_DriverPara driver_para{};  // 驱动层参数 (CAN 总线 / ID / 型号)
    Motor_Para_t motor_para{};           // 电机通用参数 (方向 / 零点 / 减速比)
    MotorTest_CtrlPara ctrl_para{};      // 控制算法参数
};

/*
 * ============================ 参数实例 (按模式选择) ============================
 */

#if MOTOR_TEST_MODE == MOTOR_TEST_MODE_PID_6020

// 6020 (电流模式) + 双环 PID
// 角度环: 输入 deg，输出目标转速 rpm；速度环: 输入 rpm，输出力矩 N·m
inline constexpr MotorTest_Para MOTOR_TEST_PARA = {
    .driver_para = {
        .motor_type = DJI_Motor_Type::DJI_6020_Current,  // 作业要求: 电流控制模式
        .can_type = CAN_TYPE_1,
        .motor_id = 1  // 电调拨码 ID (指示灯闪几下就是几)
    },
    .motor_para = {
        .reverse = false,
        .encoder_zero_pos = 0.0f,  // 正弦围绕"起始位置"摆动，零点不影响结果
        .reduction_rate = 1.0f,
        .use_angle_limit = false,  // 无机械限位，靠波形与限幅保护
        .power_type = PowerType::Gimbal
    },
    .ctrl_para = {
        .speed_pid = {
            .K_P = 0.08f,   // N·m/rpm
            .K_I = 0.02f,   // N·m/(rpm·s)
            .K_D = 0.0f,
            .I_Out_Max = 0.6f,  // N·m
            .Out_Max = MOTOR_TEST_TORQUE_LIMIT_6020,
            .D_T = 0.001f,
            .D_First = PID_D_First_ENABLE  // 微分先行: 对测量值求导，避免目标突变冲击
        },
        .angle_pid = {
            .K_P = 1.5f,        // rpm/deg
            .K_I = 0.0f,
            .K_D = 0.0f,
            .Out_Max = 150.0f,  // 目标转速上限 rpm (30°正弦的峰值只需约 10.5 rpm)
            .D_T = 0.001f
        }
    }
};

#elif MOTOR_TEST_MODE == MOTOR_TEST_MODE_PID_4340

// 4340 (达妙, MIT 模式) + 双环 PID
// PMAX/VMAX/TMAX 必须与 DMTool 写入电机的一致（三者都参与 MIT 帧归一化）：
//   PMAX 决定角度解算范围，框架要求多圈固定 12.5664 (=4π)
//   VMAX 决定速度指令量程，TMAX 决定力矩指令量程与限幅
// 依据达妙官方《电机参数配置》教程「以 4340 为例」的实例：
//   PMAX 12.5664 / VMAX 10 / TMAX 28
// PMAX 为教程红圈标注值（解决编码器飘），VMAX/TMAX 取自该实例；必须与 DMTool 写入电机的一致
inline constexpr MotorTest_Para MOTOR_TEST_PARA = {
    .driver_para = {
        .can_type = CAN_TYPE_1,
        .can_id = 0,     // 作业要求: CAN ID = 0
        .master_id = 1,  // 作业要求: MST ID = 1
        .PMAX = 12.5664f,
        .VMAX = 10.0f,  // 官方教程「以 4340 为例」实例值
        .TMAX = 28.0f   // 必须与 DMTool 中 TMAX 一致
    },
    .motor_para = {
        .reverse = false,
        .encoder_zero_pos = 0.0f,  // 达妙零点用 DMTool 标定，这里保持 0
        .reduction_rate = 1.0f,    // 减速比已包含在电机输出端编码器中
        .use_angle_limit = false,
        .power_type = PowerType::Gimbal
    },
    .ctrl_para = {
        .speed_pid = {
            .K_P = 0.8f,  // N·m/rpm
            .K_I = 0.0f,
            .K_D = 0.0f,
            .I_Out_Max = 1.0f,
            .Out_Max = MOTOR_TEST_TORQUE_LIMIT_4340,
            .D_T = 0.001f,
            .D_First = PID_D_First_ENABLE
        },
        .angle_pid = {
            .K_P = 5.0f,        // rpm/deg
            .K_I = 0.0f,
            .K_D = 0.0f,
            .Out_Max = 120.0f,  // 目标转速上限 rpm
            .D_T = 0.001f
        }
    }
};

#elif MOTOR_TEST_MODE == MOTOR_TEST_MODE_SMC_4340

// 4340 (达妙, MIT 模式) + SMC
// 驱动参数同上：PMAX=12.5664 / VMAX=10 / TMAX=28，必须与 DMTool 一致
// j 是最关键的增益：物理上是"等效惯量"，实际调参时当作总增益用
inline constexpr MotorTest_Para MOTOR_TEST_PARA = {
    .driver_para = {
        .can_type = CAN_TYPE_1,
        .can_id = 0,
        .master_id = 1,
        .PMAX = 12.5664f,
        .VMAX = 10.0f,  // 官方教程「以 4340 为例」实例值
        .TMAX = 28.0f
    },
    .motor_para = {
        .reverse = false,
        .encoder_zero_pos = 0.0f,
        .reduction_rate = 1.0f,
        .use_angle_limit = false,
        .power_type = PowerType::Gimbal
    },
    .ctrl_para = {
        .c = 30.0f,             // 滑模面系数 (1/s)，越大收敛越快、越容易抖
        .k = 300.0f,            // 线性趋近项 (1/s)
        .q = 3.0f,             // 误差幂指数分子
        .p = 5.0f,             // 误差幂指数分母 (q/p = 0.6)
        .u_max = MOTOR_TEST_TORQUE_LIMIT_4340,
        .j = 5e-4f,            // 等效惯量 N·m/(deg/s²)，跟不上就 10 倍地加
        .epsilon = 5.0f,       // 切换项系数，越大越"硬"
        .error_epsilon = 0.5f, // 误差正则化阈值 (deg)，防止 0 附近除零放大噪声
        .d_t = 0.001f,         // 控制周期，与任务周期一致
        .boundary_layer = 5.0f,  // 饱和函数边界层，0 表示符号函数 (更抖)
        .k_acc = 5e-4f         // 目标加速度前馈增益，一般与 j 相同
    }
};

#else  // MOTOR_TEST_MODE_SMC_6020

// 6020 (电流模式) + SMC
inline constexpr MotorTest_Para MOTOR_TEST_PARA = {
    .driver_para = {
        .motor_type = DJI_Motor_Type::DJI_6020_Current,
        .can_type = CAN_TYPE_1,
        .motor_id = 1
    },
    .motor_para = {
        .reverse = false,
        .encoder_zero_pos = 0.0f,
        .reduction_rate = 1.0f,
        .use_angle_limit = false,
        .power_type = PowerType::Gimbal
    },
    .ctrl_para = {
        .c = 10.0f,
        .k = 25.0f,
        .q = 3.0f,
        .p = 5.0f,
        .u_max = MOTOR_TEST_TORQUE_LIMIT_6020,
        .j = 1e-4f,
        .epsilon = 8.0f,
        .error_epsilon = 0.5f,
        .d_t = 0.001f,
        .boundary_layer = 5.0f,
        .k_acc = 1e-4f
    }
};

#endif

#endif  // MOTOR_TEST_PARA_H

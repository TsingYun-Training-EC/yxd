#ifndef MOTOR_TEST_CONFIG_H
#define MOTOR_TEST_CONFIG_H

#include <cstdint>

/**
 * @file MotorTest_Config.h
 * @brief 电机闭环测试 (培训作业) 的开关与波形配置
 * @details 同一台电机的驱动只能注册一次 (CAN ID 冲突)，因此"电机 + 算法"的组合
 *          用编译期开关选择：改 MOTOR_TEST_MODE → 重新编译烧录 → 做一组实验。
 */

/*
 * 测试模式
 */
#define MOTOR_TEST_MODE_PID_6020 1  // 6020 (电流模式) + 双环 PID
#define MOTOR_TEST_MODE_PID_4340 2  // 4340 (达妙) + 双环 PID
#define MOTOR_TEST_MODE_SMC_4340 3  // 4340 (达妙) + SMC
#define MOTOR_TEST_MODE_SMC_6020 4  // 6020 (电流模式) + SMC

// 当前测试模式 (改这一行)
// 12/02 18:28 由组 1 (PID_6020) 切到组 2 (PID_4340)；组 1 已完成并取证
// 12/02 22:33 由组 2 (PID_4340) 切到组 3 (SMC_4340)；组 2 已完成并取证
//  组 2 最终参数 (留档，勿删): speed_pid K_P=0.8 K_I=0 I_Out_Max=1.0 Out_Max=3.0
//                            angle_pid K_P=5.0 K_I=0 Out_Max=120 rpm
//  组 3 沿用组 2 的接线 (4340 普通红黑 CAN 线直连 CAN1) 与 DMTool 参数，只改本宏
#define MOTOR_TEST_MODE MOTOR_TEST_MODE_SMC_4340

/*
 * 正弦跟踪波形
 */

constexpr float MOTOR_TEST_AMPLITUDE_DEG = 30.0f;  // 振幅 (deg)，作业要求 30
constexpr float MOTOR_TEST_PERIOD_S = 3.0f;        // 周期 (s)，作业要求 3

constexpr uint32_t MOTOR_TEST_HOLD_MS = 1000;  // 起振前在原位的保持时间 (ms)，防止一上电就甩

/*
 * 安全限制
 * @attention 首次上电调试时，务必先把输出限幅改小，确认方向与反馈正常后再放开
 */

constexpr float MOTOR_TEST_TORQUE_LIMIT_6020 = 1.2f;  // 6020 输出力矩上限 (N·m)，满量程约 2.22
// 4340 输出力矩上限 (N·m)，满量程 TMAX=28
// 12/02 22:35 切组 3 SMC_4340：新算法参数未验证，按指导书 5.5 顺序第 1 步先降到 1.0 防意外甩动；
//  调稳 / 录视频前若力矩不够再放回 3.0（组 2 PID_4340 验收时用的是 3.0，复现组 2 需改回）
constexpr float MOTOR_TEST_TORQUE_LIMIT_4340 = 1.0f;

/*
 * 速度环单独调试开关（按培训建议：PID 先调速度环，再在此之上调角度环）
 * 置 1：电机以 MOTOR_TEST_SPEED_TEST_RPM 匀速转动、关闭角度环，
 *       绘图 4 通道变为 speed_ref / speed_now / speed_err / torque，
 *       专门用来整定 ctrl_para.speed_pid 的 K_P / K_I。
 * 置 0：正常做 30° / 3s 正弦跟踪（作业验收状态）。
 * @attention 仅对 PID 模式生效；调完速度环务必改回 0 再录视频，否则不是正弦跟踪！
 */
#define MOTOR_TEST_SPEED_LOOP_ONLY 0
constexpr float MOTOR_TEST_SPEED_TEST_RPM = 10.0f;  // 匀速测试目标转速 (rpm)，约等于正弦峰值转速 10.5 rpm

#endif  // MOTOR_TEST_CONFIG_H

#pragma once

/**
 * @file    monitor_params.h
 * @brief   监控与保护功能参数文件。
 * @details
 *          本文件用于集中管理掉线保护、过温保护、
 *          过速保护、调试周期、UI 周期等参数。
 */

/* ========================= 电机掉线与过温保护 ======================== */

#define MOTOR_LOST_TIMEOUT             200U     /* 电机掉线判定阈值，单位：tick */
#define MOTOR_MAX_TEMP                 100.0f    /* 电机过温保护阈值，单位：摄氏度 */
  
/* ========================= 云台保护与稳定参数 ======================== */

#define GIMBAL_OVERSPEED_LIMIT         800.0f   /* 云台速度保护阈值 */
#define GIMBAL_OVERSPEED_HOLD_TICKS    800U     /* 云台超速持续判定时间，单位：tick */
#define GIMBAL_STARTUP_PROTECT_TICKS   800U     /* 云台上电保护时间，单位：tick */
#define GIMBAL_HOMING_STABLE_TICKS     200U     /* 云台回零稳定判定时间，单位：tick */

/* ========================= 调试与 UI 周期参数 ======================== */

#define DEBUG_SERIALPLOT_PERIOD_MS     10U      /* SerialPlot 调试发送周期，单位：ms */
#define UI_WORK_CYCLE_MS               850U     /* UI 工作周期，单位：ms */
#define UI_SEND_CYCLE_MS               40U      /* UI 发送周期，单位：ms */
/* =========================== 双板链路超时 ============================ */

#define BOARDLINK_CHASSIS_OFFLINE_MS   100U     /* 底盘板掉线判定时间，单位：ms */
#define BOARDLINK_GIMBAL_OFFLINE_MS    100U     /* 云台板掉线判定时间，单位：ms */
#define KEYMOUSE_OFFLINE_TIMEOUT_MS    100U     /* 键鼠链路超时阈值，单位：ms */
#define TRANS_LINK_TIMEOUT_MS          120U     /* 图传/链路超时阈值，单位：ms */

#define IMU_WATCHDOG_TIMEOUT_MS         200U     /* IMU 看门狗超时阈值，单位：ms */

#define REMOTE_WATCHDOG_TIMEOUT_MS      50U

#define JUDGE_WATCHDOG_TIMEOUT_MS       300U

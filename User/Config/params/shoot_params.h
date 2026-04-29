#pragma once

/**
 * @file    shoot_params.h
 * @brief   发射功能参数文件。
 * @details
 *          本文件用于集中管理摩擦轮、拨弹轮、热量模型、
 *          发射控制阈值等参数。
 */

/* =========================== 射速档位参数 ============================ */

#define MAXSPEED1 10U /* 档位 1 目标弹速 */
#define MAXSPEED2 16U /* 档位 2 目标弹速 */
#define MAXSPEED3 22U /* 档位 3 目标弹速 */
#define MAXSPEED4 30U /* 档位 4 目标弹速 */

/* ========================= 典型弹速目标值 ============================ */

#define SHOOT_SPEED_15 15.0f /* 15m/s 档位目标弹速 */
#define SHOOT_SPEED_18 18.0f /* 18m/s 档位目标弹速 */
#define SHOOT_SPEED_30 30.0f /* 30m/s 档位目标弹速 */

/* ====================== 热量与拨弹结构基础参数 ======================= */

#define SHOOT_HEAT_LIMIT 230U  /* 默认热量上限 */
#define STIR_STEP_ANGLE 150.0f /* 每发对应的拨弹角度，单位：deg */

/* ========================== 拨弹电机 PID ============================= */

#define STIR_S_KP 30.0f  /* 拨弹速度环 P */
#define STIR_S_KI 0.0f   /* 拨弹速度环 I */
#define STIR_S_KD 0.0f   /* 拨弹速度环 D */
#define STIR_A_KP 200.0f /* 拨弹角度环 P */
#define STIR_A_KI 0.0f   /* 拨弹角度环 I */
#define STIR_A_KD 0.0f   /* 拨弹角度环 D */

/* ======================== 鼠标触发容错窗口 =========================== */

#define SHOOT_CLICK_FIRE_LATCH_TICKS 60U /* 单击触发保持时间，单位：tick */
#define SHOOT_HOLD_FIRE_LATCH_TICKS 12U  /* 长按触发容错时间，单位：tick */

/* =========================== 热量模型参数 ============================ */

#define SHOOT_HEAT_PER_SHOT_17MM 10.0f  /* 17mm 弹丸每发热量增量 */
#define SHOOT_HEAT_RESERVE_DEFAULT 1.0f /* 默认热量保留量 */

#ifndef SHOOT_CAN_STIR_CHANNEL
#define SHOOT_CAN_STIR_CHANNEL CAN_BUS_CHASSIS_MOTOR_CHANNEL
#endif

#ifndef SHOOT_CAN_FRIC_CHANNEL
#define SHOOT_CAN_FRIC_CHANNEL CAN_BUS_GIMBAL_MOTOR_CHANNEL
#endif

#ifndef SHOOT_FRIC_DEFAULT_RPM
#define SHOOT_FRIC_DEFAULT_RPM 7000.0f
#endif

#ifndef SHOOT_FRIC_DM_REDUCTION_RATE
#define SHOOT_FRIC_DM_REDUCTION_RATE 19.203f
#endif

#ifndef SHOOT_FRIC_ENABLE_INTERVAL_MS
#define SHOOT_FRIC_ENABLE_INTERVAL_MS 10U
#endif

#ifndef SHOOT_FEED_SPEED_RPM
#define SHOOT_FEED_SPEED_RPM 12000.0f
#endif

#ifndef SHOOT_SINGLE_COOLDOWN_TICKS
#define SHOOT_SINGLE_COOLDOWN_TICKS 5U
#endif

#ifndef SHOOT_FEED_READY_ERR_DEG
#define SHOOT_FEED_READY_ERR_DEG (STIR_STEP_ANGLE * 3.0f)
#endif

#ifndef SHOOT_COOLING_RATE_DEFAULT
#define SHOOT_COOLING_RATE_DEFAULT 20.0f
#endif

#ifndef SHOOT_HEAT_SYNC_JUMP_DEG
#define SHOOT_HEAT_SYNC_JUMP_DEG 360.0f
#endif

#ifndef SHOOT_JAM_ANGLE_ERR_DEG
#define SHOOT_JAM_ANGLE_ERR_DEG 10.0f
#endif

#ifndef SHOOT_JAM_SPEED_RPM
#define SHOOT_JAM_SPEED_RPM 200.0f
#endif

#ifndef SHOOT_JAM_TORQUE_NM
#define SHOOT_JAM_TORQUE_NM 8.0f
#endif

#ifndef SHOOT_JAM_CHECK_TICKS
#define SHOOT_JAM_CHECK_TICKS 30U
#endif

#ifndef SHOOT_JAM_REVERSE_TICKS
#define SHOOT_JAM_REVERSE_TICKS 80U
#endif

#ifndef SHOOT_JAM_REVERSE_RATIO
#define SHOOT_JAM_REVERSE_RATIO 0.4f
#endif
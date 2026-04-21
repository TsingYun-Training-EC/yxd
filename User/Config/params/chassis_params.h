#pragma once

/**
 * @file    chassis_params.h
 * @brief   底盘功能参数文件。
 * @details
 *          本文件用于集中管理底盘相关的几何参数、运动学参数和控制参数。
 */

/* =========================== 底盘结构类型 ============================ */

/* #define MECANUM_CHASSIS */           /* 麦克纳姆轮底盘 */
#define OMNI_DIRECTIONAL_CHASSIS        /* 全向轮底盘 */

/* ========================= 电机与运动学换算 ========================== */

#define CHASSIS_MOTOR_SPEED_K          2380.0f  /* 底盘线速度到电机目标转速的换算系数 */
#define MAX_MOTOR_RPM                  9000.0f  /* 底盘驱动电机允许的最大转速，单位：rpm */
#define YAW_ENCODER_MAX                360.0f   /* 底盘跟随用的偏航角满量程，单位：deg */
#define YAW_INIT_ERR                   0.0f     /* 底盘初始偏航误差补偿，单位：deg */

/* =========================== 底盘几何尺寸 ============================ */

#define CHASSIS_WHEEL_BASE             0.40f    /* 轴距，单位：m */
#define CHASSIS_WHEEL_TRACK            0.40f    /* 轮距，单位：m */
#define CHASSIS_WHEEL_RADIUS           0.076f   /* 轮半径，单位：m */
#define WHEEL_DIAMETER                 0.1525f  /* 轮直径，单位：m */

/* =========================== 底盘速度限制 ============================ */

#define CHASSIS_MAX_SPEED              5.0f     /* 底盘最大平移速度，单位：m/s */
#define ROTATE_SPEED_K                 0.07f    /* 旋转速度附加缩放系数 */
#define CHASSIS_SPEED_K                0.85f    /* 底盘总体速度缩放系数 */

/* ========================== 底盘跟随环 PID =========================== */

#define YAW_FOLLOW_KP                  0.12f    /* 底盘跟随云台时的偏航比例系数 */
#define YAW_FOLLOW_KI                  0.0f     /* 底盘跟随云台时的偏航积分系数 */
#define YAW_FOLLOW_KD                  0.0f     /* 底盘跟随云台时的偏航微分系数 */

/* ========================= 底盘电机速度环 PID ======================== */

#define CHASSIS_MOTOR_PID_KP           10.0f    /* 底盘电机速度环比例系数 */
#define CHASSIS_MOTOR_PID_KI           0.0f     /* 底盘电机速度环积分系数 */
#define CHASSIS_MOTOR_PID_KD           0.0f     /* 底盘电机速度环微分系数 */

/* ========================= 遥控输入映射参数 ========================== */

#define CHASSIS_RC_STICK_TO_VEL_DIV    350.0f   /* 遥控摇杆到平移速度的映射分母 */
#define CHASSIS_RC_STICK_TO_W_DIV      500.0f   /* 遥控摇杆到旋转速度的映射分母 */

/* =========================== 小陀螺参数 ============================== */

#define CHASSIS_REMOTE_SPIN_SPEED      2.0f     /* 遥控模式小陀螺默认转速，单位：rad/s */
#define CHASSIS_KEYMOUSE_SPIN_SPEED    3.5f     /* 键鼠模式小陀螺默认转速，单位：rad/s */

/* =========================== 滤波参数 ================================ */

#define CHASSIS_YAW_ERROR_FILTER_ALPHA 0.25f    /* 底盘偏航误差一阶滤波系数 */

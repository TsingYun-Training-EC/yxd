#pragma once

/**
 * @file    gimbal_params.h
 * @brief   云台功能参数文件。
 * @details
 *          本文件用于集中管理云台相关的机构参数、控制参数和保护参数。
 */

/* =========================== 编码器零位 ============================== */

#define GIMBAL_YAW_ZERO                6836.0f  /* Yaw 轴编码器零位原始值 */
#define GIMBAL_PITCH_ZERO              4324.0f  /* Pitch 轴编码器零位原始值 */

/* =========================== 机械限位参数 ============================ */

#define GIMBAL_PITCH_MAX               20.0f    /* Pitch 最大机械角度，单位：deg */
#define GIMBAL_PITCH_MIN               -18.0f   /* Pitch 最小机械角度，单位：deg */
#define GIMBAL_YAW_MAX                 180.0f   /* Yaw 最大角度，单位：deg */
#define GIMBAL_YAW_MIN                 -180.0f  /* Yaw 最小角度，单位：deg */

/* ========================== 机构与补偿参数 =========================== */

#define GIMBAL_PITCH_OUTPUT_DIR        1.0f     /* Pitch 输出方向系数 */
#define GIMBAL_YAW_OUTPUT_DIR          1.0f     /* Yaw 输出方向系数 */
#define FIRCTION_COMPENSATE_Y          0.0f     /* Yaw 摩擦补偿 */
#define FIRCTION_COMPENSATE_P          200.0f   /* Pitch 摩擦补偿 */
#define GRAVITY_COMPENSATE             1.0f     /* 重力补偿总开关系数 */

#define PITCH_GRAVITY_GAIN             0.0f     /* Pitch 重力补偿增益 */
#define PITCH_MASS                     0.30f    /* Pitch 负载等效质量，单位：kg */
#define PITCH_ARM_LENGTH               0.16f    /* Pitch 重心力臂长度，单位：m */
#define PITCH_INSTALL_PHI              4.5f     /* Pitch 安装偏角，单位：deg */
#define PITCH_SPRING_K                 260.0f   /* Pitch 等效弹性系数 */
#define PITCH_SPRING_REST_ANGLE        9.0f     /* Pitch 弹性平衡角，单位：deg */

/* ========================== Pitch 双环 PID =========================== */

#define PITCH_KP_S                     190.0f   /* Pitch 速度环 P */
#define PITCH_KI_S                     0.3f     /* Pitch 速度环 I */
#define PITCH_KD_S                     0.01f    /* Pitch 速度环 D */
#define PITCH_KP_A                     15.0f    /* Pitch 角度环 P */
#define PITCH_KI_A                     0.0f     /* Pitch 角度环 I */
#define PITCH_KD_A                     0.0f     /* Pitch 角度环 D */

/* =========================== Yaw 双环 PID ============================ */

#define YAW_KP_S                       175.0f   /* Yaw 速度环 P */
#define YAW_KI_S                       0.8f     /* Yaw 速度环 I */
#define YAW_KD_S                       0.05f    /* Yaw 速度环 D */
#define YAW_KP_A                       15.0f    /* Yaw 角度环 P */
#define YAW_KI_A                       0.1f     /* Yaw 角度环 I */
#define YAW_KD_A                       0.0f     /* Yaw 角度环 D */

/* ========================== 人工输入灵敏度 =========================== */

#define GIMBAL_RC_SENSITIVITY          0.3f     /* 遥控模式云台灵敏度 */
#define GIMBAL_MOUSE_SENSITIVITY_X     0.002f   /* 鼠标 X 轴到 Yaw 的灵敏度 */
#define GIMBAL_MOUSE_SENSITIVITY_Y     0.0015f  /* 鼠标 Y 轴到 Pitch 的灵敏度 */

/* ============================= 滤波参数 ============================== */

#define GIMBAL_DEFAULT_FILTER_ALPHA    0.15f    /* 云台默认速度滤波系数 */
#define PITCH_FILTER_ALPHA             0.05f    /* Pitch 速度滤波系数 */
#define YAW_FILTER_ALPHA               0.18f    /* Yaw 速度滤波系数 */

/* =========================== 回零保护参数 ============================ */

#define GIMBAL_HOMING_THRESHOLD        2.5f     /* 云台回零角度阈值，单位：deg */
#define GIMBAL_STARTUP_DELAY_TICKS     800U     /* 上电后控制延时，单位：tick */
#define GIMBAL_STAY_AT_ZERO_TICKS      200U     /* 回零稳定判定计数，单位：tick */

/* =========================== 旋转补偿参数 ============================ */

#define PITCH_SPIN_COMP                50.0f    /* Pitch 小陀螺补偿系数 */
#define YAW_SPIN_COMP                  -2650.0f /* Yaw 小陀螺补偿系数 */

/* ======================== Pitch PID 限幅参数 ========================= */

#define PITCH_ANGLE_I_SEPARATE_TH      2.0f     /* Pitch 角度环积分分离阈值 */
#define PITCH_SPEED_I_SEPARATE_TH      10.0f    /* Pitch 速度环积分分离阈值 */
#define PITCH_ANGLE_I_OUT_MAX          50.0f    /* Pitch 角度环积分输出上限 */
#define PITCH_ANGLE_OUT_MAX            5000.0f  /* Pitch 角度环总输出上限 */
#define PITCH_SPEED_I_OUT_MAX          10000.0f /* Pitch 速度环积分输出上限 */
#define PITCH_DEBUG_MANUAL_COMP_VAL    5500.0f  /* Pitch 手动补偿调试值 */

/* ========================= Yaw PID 限幅参数 ========================== */

#define YAW_ANGLE_I_SEPARATE_TH        1.5f     /* Yaw 角度环积分分离阈值 */
#define YAW_SPEED_I_SEPARATE_TH        10.0f    /* Yaw 速度环积分分离阈值 */
#define YAW_ANGLE_I_OUT_MAX            50.0f    /* Yaw 角度环积分输出上限 */
#define YAW_SPEED_I_OUT_MAX            10000.0f /* Yaw 速度环积分输出上限 */

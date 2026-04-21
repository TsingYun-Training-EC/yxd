#pragma once

#include "usart.h"

/**
 * @file    board_params.h
 * @brief   板级资源与硬件映射参数文件。
 * @details
 *          本文件用于集中管理与板级硬件资源绑定的参数。
 *          这里建议只放：
 *          1. CAN/FDCAN 通道分配。
 *          2. UART 串口映射。
 *          3. 电机 ID 和硬件接口映射。
 *          4. 调试链路与协议头字节等板级常量。
 */

/* ========================= FDCAN 逻辑通道分配 ========================= */

#define CAN_BUS_GIMBAL_MOTOR_CHANNEL   1U       /* 云台电机所在 FDCAN 通道编号 */
#define CAN_BUS_CHASSIS_MOTOR_CHANNEL  2U       /* 底盘电机所在 FDCAN 通道编号 */
#define CAN_BUS_BOARD_LINK_CHANNEL     3U       /* 双板通信所在 FDCAN 通道编号 */
#define CAN_BUS_SUPERCAP_CHANNEL       1U       /* 超级电容所在 FDCAN 通道编号 */

/* =========================== 串口编号定义 ============================ */

#define RC_UART_ID                     5U       /* 遥控器串口逻辑编号 */
#define REFEREE_UART_ID                6U       /* 裁判系统串口逻辑编号 */
#define VISION_UART_ID                 1U       /* 自瞄/视觉串口逻辑编号 */

/* =========================== 串口句柄映射 ============================ */

#define REMOTE_UART                    huart5   /* 遥控器接收使用的 UART 句柄 */
#define SERIALPLOT_UART                huart1   /* SerialPlot 调试使用的 UART 句柄 */
#define TRANSMISSION_UART              huart7   /* 图传链路使用的 UART 句柄 */
#define JUDGE_UART                     huart7   /* 裁判系统使用的 UART 句柄 */
#define AIM_UART                       huart1   /* 自瞄通信使用的 UART 句柄 */
#define IMU_UART                       huart10  /* IMU 使用的 UART 句柄 */

/* ========================= 通用串口协议参数 ========================== */

#define SERIAL_BAUDRATE                115200U  /* 默认调试串口波特率 */
#define FRAME_HEADER_BYTE1             0xAAU    /* 串口协议帧头字节 1 */
#define FRAME_HEADER_BYTE2             0x55U    /* 串口协议帧头字节 2 */
#define SERIALPLOT_PERIOD              10U      /* SerialPlot 发送周期，单位：ms */

/* =========================== IMU 接口参数 ============================ */

#define IMU_FEEDBACK_SCALE_ENABLE      1        /* 是否启用 IMU 数据缩放或修正流程 */

/* =========================== 摩擦轮电机映射 ========================== */

#define FRIC_L_ID_M                    1U       /* 左摩擦轮主控 ID */
#define FRIC_R_ID_M                    2U       /* 右摩擦轮主控 ID */
#define FRIC_M_ID_M                    3U       /* 中摩擦轮主控 ID */

#define FRIC_L_ID_C                    6U       /* 左摩擦轮 CAN ID */
#define FRIC_R_ID_C                    7U       /* 右摩擦轮 CAN ID */
#define FRIC_M_ID_C                    5U       /* 中摩擦轮 CAN ID */

/* ========================= 云台与拨弹电机映射 ======================== */

#define STIR_ID                        5U       /* 拨弹电机 ID */
#define PITCH_ID                       5U       /* Pitch 电机 ID */
#define YAW_ID                         5U       /* Yaw 电机 ID */

/* =========================== 底盘电机映射 ============================ */

#define FL_MOTOR_ID                    3U       /* 左前轮电机 ID */
#define FR_MOTOR_ID                    2U       /* 右前轮电机 ID */
#define BL_MOTOR_ID                    1U       /* 左后轮电机 ID */
#define BR_MOTOR_ID                    4U       /* 右后轮电机 ID */

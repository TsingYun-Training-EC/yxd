#pragma once

/**
 * @file    board_link_params.h
 * @brief   双板通信功能参数文件。
 * @details
 *          本文件用于集中管理板间 CAN ID、
 *          板间链路超时阈值及相关通信参数。
 */

/* =========================== 双板 CAN ID ============================= */

#define CAN_ID_C2G_RC1                 0x111U   /* 底盘到云台：遥控数据包 1 */
#define CAN_ID_C2G_RC2                 0x112U   /* 底盘到云台：遥控数据包 2 */
#define CAN_ID_C2G_REF                 0x113U   /* 底盘到云台：裁判系统数据包 */
#define CAN_ID_G2C_CTRL                0x114U   /* 云台到底盘：控制量数据包 */
#define CAN_ID_G2C_KM1                 0x115U   /* 云台到底盘：键鼠数据包 1 */
#define CAN_ID_G2C_KM2                 0x116U   /* 云台到底盘：键鼠数据包 2 */



#pragma once

/**
 * @file    board_link_params.h
 * @brief   双板通信功能参数文件。
 * @details
 *          本文件用于集中管理板间 CAN ID、
 *          板间链路超时阈值及相关通信参数。
 */

/* =========================== 双板 CAN ID ============================= */

#define CAN_ID_C2G_RC1 0x111U  /* 底盘到云台：遥控数据包 1 */
#define CAN_ID_C2G_RC2 0x112U  /* 底盘到云台：遥控数据包 2 */
#define CAN_ID_C2G_REF 0x113U  /* 底盘到云台：裁判系统数据包 */
#define CAN_ID_G2C_CTRL 0x114U /* 云台到底盘：控制量数据包 */
#define CAN_ID_G2C_KM1 0x115U  /* 云台到底盘：键鼠数据包 1 */
#define CAN_ID_G2C_KM2 0x116U  /* 云台到底盘：键鼠数据包 2 */

/**
 * @brief 板间通信最多允许注册的发送数据包数量。
 *
 * @details
 * 每调用一次 RegisterTx() 就会占用一个发送槽位。
 * 例如云台到底盘发送控制量、键鼠包 1、键鼠包 2，
 * 就会占用 3 个 TX item。
 */
#define BOARDLINK_MAX_TX_ITEMS 8U

/**
 * @brief 板间通信最多允许注册的接收数据包数量。
 *
 * @details
 * 每调用一次 RegisterRx() 就会占用一个接收槽位，
 * 同时也会注册一个 CAN_Device_t 到 CANTask。
 */
#define BOARDLINK_MAX_RX_ITEMS 8U

/**
 * @brief 注册失败时返回的无效索引。
 *
 * @details
 * RegisterTx() / RegisterRx() 成功时返回槽位编号，
 * 失败时返回该值。常见失败原因：
 * - 未 Init()
 * - pack / unpack 回调为空
 * - 注册数量超过 BOARDLINK_MAX_TX_ITEMS 或 BOARDLINK_MAX_RX_ITEMS
 */
#define BOARDLINK_INVALID_INDEX 0xFFU

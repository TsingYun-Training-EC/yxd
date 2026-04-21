#pragma once

/**
 * @file    power_params.h
 * @brief   功率功能参数文件。
 * @details
 *          本文件用于集中管理功率限制、功率分配、
 *          超级电容策略以及相关控制器参数。
 */

/* ========================= 超级电容协议参数 ========================== */

#define SUPERCAP_RX_CAN_ID             0x051U   /* 超级电容接收 CAN ID */
#define SUPERCAP_TX_CAN_ID             0x061U   /* 超级电容发送 CAN ID */

/* ====================== 超级电容时序与看门狗参数 ===================== */

#define SUPERCAP_WATCHDOG_THRESHOLD    100U     /* 超级电容掉线判定阈值，单位：tick */
#define SUPERCAP_STARTUP_TIME_TICKS    1000U    /* 超级电容上电启动等待时间，单位：tick */

/* =========================== 功率控制器参数 ========================== */

#define POWER_PD_KP                    10.0f    /* 功率控制器比例系数 */
#define MIN_MAXPOWER_CONFIGURED        50.0f    /* 允许配置的最小最大功率 */

/* ======================== 功率模型默认参数 =========================== */

#define POWER_MODEL_K1_DEFAULT         0.003f   /* 功率模型参数 k1 */
#define POWER_MODEL_K2_DEFAULT         0.06f    /* 功率模型参数 k2 */
#define POWER_MODEL_K3_DEFAULT         2.5f     /* 功率模型参数 k3 */
#define POWER_MODEL_LAMBDA_DEFAULT     0.9999f  /* RLS 遗忘因子 */

/* =========================== 固定功率档位 ============================ */

#define POWER_LIMIT_LEVEL1             45U      /* 一级功率限制阈值，单位：W */

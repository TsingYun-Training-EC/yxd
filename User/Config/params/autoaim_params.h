#pragma once

/**
 * @file    autoaim_params.h
 * @brief   自瞄功能参数文件。
 * @details
 *          本文件用于集中管理视觉输入补偿、
 *          跟踪参数和开火判据相关参数。
 */

/* =========================== 自瞄补偿参数 ============================ */

#define AUTOAIM_PITCH_COMP_K           (-1.5f)  /* Pitch 自瞄旋转补偿系数 */
#define AUTOAIM_YAW_COMP_K             (-10.0f) /* Yaw 自瞄旋转补偿系数 */

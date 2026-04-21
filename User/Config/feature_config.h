#pragma once

#include "board_config.h"

/**
 * @file    feature_config.h
 * @brief   Feature switches derived from board role.
 * @details
 *          This file should only hold ENABLE_* style feature switches.
 *          It may depend on board role, but it should not store tunable values.
 */

#if defined(__GIMBAL__BOARD__)
#define ENABLE_BOARD_GIMBAL
#define ENABLE_JUDGE_TRANSMISSION
#define ENABLE_MINIPC_AIM
#define ENABLE_IMU
#endif

#if defined(__CHASSIS__BOARD__)
#define ENABLE_BOARD_CHASSIS
#define ENABLE_CHASSIS
#define ENABLE_FRIC
#define ENABLE_SHOOT_FIRE
#define ENABLE_JUDGE_NORMAL
#define ENABLE_REMOTE_UART
#define ENABLE_SUPERCAP_CHASSIS
#define ENABLE_UI
#endif

#if defined(ENABLE_JUDGE_NORMAL) && defined(ENABLE_JUDGE_TRANSMISSION)
#error "ENABLE_JUDGE_NORMAL and ENABLE_JUDGE_TRANSMISSION cannot be enabled at the same time."
#endif

#define ENABLE_HEAT_PROTECT      1
#define ENABLE_POWER_LIMITATION  1
#define ENABLE_WATCHDOG          1

#define ENABLE_SERIALPLOT
#define SERIALPLOT_ENABLE

/* #define ENABLE_DEBUGCOMMAND */

#define CAR_WITH_JUDGE

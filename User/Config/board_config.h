#pragma once

/**
 * @file    board_config.h
 * @brief   Board role selection.
 * @details
 *          This file should only describe what board we are building for.
 *          Do not place feature switches or tunable parameters here.
 */

/* Select exactly one board role. */
/* #define __GIMBAL__BOARD__ */
#define __CHASSIS__BOARD__

#if defined(__GIMBAL__BOARD__) && defined(__CHASSIS__BOARD__)
#error "__GIMBAL__BOARD__ and __CHASSIS__BOARD__ cannot be enabled at the same time."
#endif

#if !defined(__GIMBAL__BOARD__) && !defined(__CHASSIS__BOARD__)
#error "Please enable exactly one board role: __GIMBAL__BOARD__ or __CHASSIS__BOARD__."
#endif

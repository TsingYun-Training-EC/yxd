#pragma once

/**
 * @file    board_config.h
 * @brief   Board role selection.
 * @details
 *          This file should only describe what board we are building for.
 *          Do not place feature switches or tunable parameters here.
 */

/*
 * Board role is selected by CMake target compile definitions:
 * - GimbalBoard  -> GIMBAL_BOARD
 * - ChassisBoard -> CHASSIS_BOARD
 */
#if defined(GIMBAL_BOARD)
#define __GIMBAL__BOARD__
#endif

#if defined(CHASSIS_BOARD)
#define __CHASSIS__BOARD__
#endif

#if defined(__GIMBAL__BOARD__) && defined(__CHASSIS__BOARD__)
#error "GIMBAL_BOARD and CHASSIS_BOARD cannot be enabled at the same time."
#endif

#if !defined(__GIMBAL__BOARD__) && !defined(__CHASSIS__BOARD__)
#error "Please build either GimbalBoard or ChassisBoard so CMake defines one board role."
#endif

#ifndef BOARD_LINK_USER_H
#define BOARD_LINK_USER_H

#if defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD) || defined(ARM_BOARD)

#include "StopMode.h"
#include "Messaging.h"

#pragma region Interface Marco Definitions

#if defined(GIMBAL_BOARD) || defined(ARM_BOARD)
#define GtoC_Interface Input
#define CtoG_Interface Output
#endif

#ifdef CHASSIS_BOARD
#define GtoC_Interface Output
#define CtoG_Interface Input
#endif

#pragma endregion

/**
 * @brief 云台->底盘 数据
 */
struct GtoC_Data
{
    StopState stop_state = StopState::Working;
    GtoC_Interface<int> x;
};

/**
 * @brief 云台->底盘 打包数据
 */
struct __packed GtoC_PackedData
{
    uint8_t stop_state : 2;
    int x;
};

/**
 * @brief 底盘->云台 数据
 */
struct CtoG_Data
{
    StopState stop_state = StopState::Working;
    CtoG_Interface<float> y;
};

/**
 * @brief 底盘->云台 打包数据
 */
struct __packed CtoG_PackedData
{
    uint8_t stop_state : 2;
    float y;
};

#endif  // defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD) || defined(ARM_BOARD)

#endif  // BOARD_LINK_USER_H

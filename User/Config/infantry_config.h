#pragma once

#define INFANTRY

#include "feature_config.h"
#include "params/params_index.h"

/**
 * @file    infantry_config.h
 * @brief   Infantry-level composition and mode selection.
 * @details
 *          This file should hold infantry-specific mode selection and
 *          high-level composition values, then aggregate all parameter files.
 */

/* Heat strategy selection. */
#define BURST
/* #define COOL */

/* Match mode selection. */
/* #define ONE_TO_ONE */
#define THREE_TO_THREE

#if defined(ONE_TO_ONE)
    #define POWER_MAX                  70.0f
    #define CHASSIS_RATE_NORMAL        0.25f
    #define CHASSIS_RATE_CAP           0.60f
    #define CHASSIS_RATE_NORMAL_SHIFT  0.50f
#elif defined(THREE_TO_THREE)
    #define POWER_MAX                  72.0f
    #define CHASSIS_RATE_NORMAL        0.30f
    #define CHASSIS_RATE_CAP           0.70f
    #define CHASSIS_RATE_NORMAL_SHIFT  0.50f
#else
    #define POWER_MAX                  70.0f
    #define CHASSIS_RATE_NORMAL        0.30f
    #define CHASSIS_RATE_CAP           0.80f
    #define CHASSIS_RATE_NORMAL_SHIFT  0.50f
#endif

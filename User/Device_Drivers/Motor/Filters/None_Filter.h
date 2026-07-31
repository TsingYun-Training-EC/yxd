#ifndef NONE_FILTER_H
#define NONE_FILTER_H

#include "Motor_Para.h"
#include "Motor_Data.h"

/**
 * @brief 空滤波器 (无实际功能，仅用作占位)
 */
class None_Filter
{
public:
    using Para_t = None_Filter_Para_t;

    static void Init(None_Filter_Para_t)
    {
    }

    static void Reset()
    {
    }

    static void Filter(Motor_Feedback_t&)
    {
    }
};

#endif  // NONE_FILTER_H

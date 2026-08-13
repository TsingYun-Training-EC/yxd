#ifndef FIRST_ORDER_FILTER_H
#define FIRST_ORDER_FILTER_H

#include "Motor_Para.h"
#include "Motor_Data.h"
#include <cassert>

/**
 * @brief 一阶滤波器
 * @details 对电机反馈的速度和角度做一阶滤波
 */
class FirstOrder_Filter
{
public:
    using Para_t = FirstOrder_Filter_Para_t;

private:
    FirstOrder_Filter_Para_t para{};

    bool has_history = false;
    float history_speed{};
    float history_angle{};

public:
    void Init(const FirstOrder_Filter_Para_t& para)
    {
        this->para = para;

        assert(0.0f < para.alpha_angle && para.alpha_angle <= 1.0f);
        assert(0.0f < para.alpha_speed && para.alpha_speed <= 1.0f);

        Reset();
    }

    void Reset()
    {
        has_history = false;
    }

    void Filter(Motor_Feedback_t& feedback)
    {
        if (has_history)
        {
            feedback.angle = para.alpha_angle * feedback.angle + (1.0f - para.alpha_angle) * history_angle;
            feedback.speed = para.alpha_speed * feedback.speed + (1.0f - para.alpha_speed) * history_speed;
        }

        history_angle = feedback.angle;
        history_speed = feedback.speed;
        has_history = true;
    }
};

#endif  // FIRST_ORDER_FILTER_H

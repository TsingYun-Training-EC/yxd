#ifndef MOTOR_BASE_H
#define MOTOR_BASE_H

#include "Motor_Para.h"
#include "Motor_Data.h"

/**
 * @brief 电机 (基类)
 */
class Motor_Base
{
protected:
    bool force_disable_flag = false;

public:
    virtual ~Motor_Base() = default;

    virtual const Motor_Para_t& GetMotorPara() const = 0;

    /**
     * @brief 获取电机特性参数
     * @return 电机特性参数
     */
    virtual const Motor_Trait_t& GetMotorTrait() const = 0;

    /**
     * @brief 获取电机反馈数据
     * @return 电机反馈数据
     */
    virtual const Motor_Feedback_t& GetFeedback() const = 0;

    /**
     * @brief 判断电机是否已使能
     * @details 失能状态下，控制算法不工作，电机无输出，但可照常读取反馈
     * @details 电机使能受SetEnabled()函数和全局使能标志控制，只有二者同时使能时，电机才会使能
     * @return 电机是否已使能
     */
    virtual bool Enabled() const = 0;

    /**
     * @brief 获取电机名称
     * @return 电机名称 (可能为空指针)
     */
    virtual const char* GetName() const = 0;

    /**
     * @brief 判断电机是否在线 (通讯是否正常)
     * @return 电机是否在线
     */
    bool Online() const
    {
        return GetFeedback().online;
    }

    /**
     * @brief 判断电机是否正在工作 (在线+使能)
     * @return 是否正在工作
     */
    bool Working() const
    {
        return Online() && Enabled();
    }

protected:
    virtual void MotorTask_Service() = 0;

    friend void MotorTask_Service(uint32_t);

public:
    static bool& __ForceDisableFlag(Motor_Base* motor)
    {
        return motor->force_disable_flag;
    }
};

#endif  // MOTOR_BASE_H

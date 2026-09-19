#ifndef MOTOR_H
#define MOTOR_H

#include <cassert>
#include "Motor_Para.h"
#include "Motor_Data.h"
#include "Driver_math.h"
#include "Motor_GlobalFlag.h"
#include "elog.h"
#include "Debug_Config.h"
#include "Motor_Config.h"
#include "JudgeUtil.h"
#include "Torque_Controller.h"
#include "None_Filter.h"
#include "MotorTask.h"
#include "cmsis_os2.h"

/**
 * @brief 电机
 * @details 这里有你需要的关于电机的一切（）
 * @tparam TDriver 电机驱动类型
 * @tparam TController 控制算法类型
 * @tparam TFilter 滤波器类型
 */
template<typename TDriver, template<typename...> typename TController = Torque_Controller, typename TFilter = None_Filter>
class Motor
{
private:
    using Controller = TController<TDriver>;

    using Driver_Para_t = typename TDriver::Para_t;
    using Controller_Para_t = typename Controller::Para_t;
    using Controller_Target_t = typename Controller::Target_t;
    using Filter_Para_t = typename TFilter::Para_t;

    static constexpr uint32_t CONTROL_TYPE = Controller::CONTROL_TYPE;

public:
    TDriver driver{};      // 电机驱动层
    Controller control{};  // 控制算法层
    TFilter filter{};      // 滤波算法

    /**
     * @brief 控制目标
     * @details 具体含义由控制算法定义
     */
    Controller_Target_t& target;

    const Motor_Feedback_t& feedback;  // 电机反馈数据

    const Motor_Trait_t& trait;  // 电机特性参数

    const Motor_Para_t& para;

    const char* name = nullptr;  // 电机名称

private:
    Motor_Para_t motor_para{};  // 电机基本参数

    MotorDriver_Feedback_t driver_feedback{};  // 驱动层反馈
    Motor_Feedback_t motor_feedback{};         // 电机反馈
    Motor_Trait_t motor_trait{};               // 电机特性参数 (由驱动层提供)

    float ext_speed_feedback = 0.0f;  // 外部速度反馈
    float ext_angle_feedback = 0.0f;  // 外部角度反馈

    bool first_enter = true;
    float angle_last_read = 0.0f;

    bool enabled = false;       // 电机是否已使能
    bool last_online = false;   // 上次是否在线
    bool last_working = false;  // 上次是否正在工作
    bool initialized = false;   // 是否已完成初始化

public:
    Motor() : target(control.target), feedback(motor_feedback), trait(motor_trait), para(motor_para)
    {
    }

    Motor(const Motor&) = delete;
    Motor(Motor&&) = delete;

    /**
     * @brief 初始化电机
     * @param driver_para 驱动层参数
     * @param motor_para 电机基本参数
     * @param control_para 控制算法参数
     * @param name 电机名称字符串 (可为空)
     * @param filter_para 滤波器参数
     */
    void Init(const Driver_Para_t& driver_para, const Motor_Para_t& motor_para, const Controller_Para_t& control_para = {}, const char* name = nullptr, const Filter_Para_t& filter_para = {})
    {
        assert(!initialized);

        this->motor_para = motor_para;
        this->name = name;

        ParaCheck();
#ifdef USE_STRICT_CHECK
        StrictParaCheck();
#endif

        // 初始化驱动层
        driver.name = name;
        driver.Init(driver_para, CONTROL_TYPE, motor_para.reverse, motor_para.control_duration);
        motor_trait = driver.GetMotorTrait();

        // 根据减速比，修正力矩常数/力矩上限
        motor_trait.torque_const *= motor_para.reduction_rate;
        motor_trait.torque_limit *= motor_para.reduction_rate;

        // 根据零点，修正编码器多圈角度上下限
        motor_trait.raw_encoder_angle_min -= motor_para.encoder_zero_pos;
        motor_trait.raw_encoder_angle_max -= motor_para.encoder_zero_pos;

        // 初始化控制算法
        control.Init(&driver, control_para, motor_trait);

        // 初始化滤波算法
        filter.Init(filter_para);

        enabled = true;
        first_enter = true;

        // 注册到全局电机表
        Motor_GlobalRegister(this, MotorTask_Service_Wrapper);

        initialized = true;
    }

    /**
     * @brief 刷新控制算法参数
     * @param control_para 控制算法参数
     */
    void RefreshPara(const Controller_Para_t& control_para)
    {
        assert(initialized);

        control.RefreshPara(control_para);
    }

    /**
     * @brief 判断电机是否在线 (通讯是否正常)
     * @return 电机是否在线
     */
    bool Online() const
    {
        assert(initialized);

        return motor_feedback.online;
    }

    /**
     * @brief 判断电机是否已使能
     * @details 失能状态下，控制算法不工作，电机无输出，但可照常读取反馈
     * @details 电机使能受SetEnabled()函数和全局使能标志控制，只有二者同时使能时，电机才会使能
     * @return 电机是否已使能
     */
    bool Enabled() const
    {
        assert(initialized);

        return enabled && Global_MotorEnabled();
    }

    /**
     * @brief 判断电机是否正在工作 (在线+使能)
     * @return 是否正在工作
     */
    bool Working() const
    {
        return Online() && Enabled();
    }

    /**
     * @brief 设置电机是否使能
     * @param enabled 是否使能
     */
    void SetEnabled(bool enabled)
    {
        assert(initialized);

        this->enabled = enabled;
    }

    /**
     * @brief 传入外部速度反馈
     * @attention 使用外部反馈时，请在每次调用Service()前传入
     * @param speed_feedback 外部速度反馈 (rpm)
     */
    void SetExtSpeedFeedback(float speed_feedback)
    {
        assert(initialized);

        ext_speed_feedback = speed_feedback;
    }

    /**
     * @brief 传入外部角度反馈
     * @attention 使用外部反馈时，请在每次调用Service()前传入
     * @param angle_feedback 外部角度反馈 (deg, 0~360)
     */
    void SetExtAngleFeedback(float angle_feedback)
    {
        assert(initialized);
        assert(0.0f <= angle_feedback && angle_feedback <= 360.0f);

        ext_angle_feedback = angle_feedback;
    }

    /**
     * @brief 获取电机特性参数
     * @return 电机特性参数
     */
    const Motor_Trait_t& GetMotorTrait() const
    {
        return motor_trait;
    }

    /**
     * @brief 自检函数
     * @return 是否正常
     */
    bool HealthCheck() const
    {
#ifdef REPORT_MOTOR_UNEXPECTED_OFFLINE
        // 电机非预期掉线警告
        // 电管口有输出，但电机掉线
        if (GetPowerOutputStatus(para.power_type) && !Online())
        {
            const char* POWER_TYPE_NAMES[] = {"MiniPC", "Chassis", "Gimbal", "Ammo-Booster"};
            elog_warn("Motor", "Motor %s unexpected offline (power type: %s)", name ?: "(unnamed)", POWER_TYPE_NAMES[(int)para.power_type]);
            return false;
        }
#endif

        return true;
    }

    /**
     * @brief 电机原始电流值 -> 力矩 (N·m)
     * @param intensity 电机原始电流值
     * @return 力矩 (N·m)
     */
    float IntensityToTorque(float intensity) const
    {
        return intensity * motor_trait.torque_const;
    }

    /**
     * @brief 力矩 (N·m) -> 电机原始电流值
     * @param torque 力矩 (N·m)
     * @return 电机原始电流值
     */
    float TorqueToIntensity(float torque) const
    {
        return torque / motor_trait.torque_const;
    }

#define ENABLE_IF_TORQUE_CONTROLLER template<typename U = Controller, std::enable_if_t<std::is_same_v<U, Torque_Controller<TDriver>>, int> = 0>
#define ENABLE_IF_INTENSITY template<typename U = Controller, std::enable_if_t<U::CONTROL_TYPE == MOTOR_INTENSITY_CONTROL, int> = 0>

    /**
     * @brief 设置输出电流
     * @param intensity 电机原始电流值
     * @attention 仅对纯力矩控制的电机有效
     */
    ENABLE_IF_TORQUE_CONTROLLER void SetIntensity(float intensity)
    {
#ifdef USE_STRICT_CHECK
        assert(-motor_trait.intensity_limit <= intensity && intensity <= motor_trait.intensity_limit);
#endif
        target.SetIntensity(intensity);
    }

    /**
     * @brief 设置输出力矩
     * @param torque 力矩 (N·m)
     * @attention 仅对纯力矩控制的电机有效
     */
    ENABLE_IF_TORQUE_CONTROLLER void SetTorque(float torque)
    {
#ifdef USE_STRICT_CHECK
        assert(-motor_trait.torque_limit <= torque && torque <= motor_trait.torque_limit);
#endif
        target.SetTorque(torque);
    }

    /**
     * @brief 获取输出电流
     * @return 电机原始电流值
     * @attention 仅对底层为力矩控制的电机有效
     */
    ENABLE_IF_INTENSITY float GetIntensity() const
    {
        return driver.GetIntensity();
    }

    /**
     * @brief 获取输出力矩
     * @return 力矩 (N·m)
     * @attention 仅对底层为力矩控制的电机有效
     */
    ENABLE_IF_INTENSITY float GetTorque() const
    {
        return IntensityToTorque(driver.GetIntensity());
    }

#undef ENABLE_IF_TORQUE_CONTROLLER
#undef ENABLE_IF_INTENSITY

private:
    void MotorTask_Service()
    {
        assert(initialized);

        if (g_motor_control_cycle % para.control_duration != 0)
            return;

        uint32_t now_ms = osKernelGetTickCount();

        driver.UpdateFeedback();
        UpdateFeedback();

        // 电机上线/掉线
#ifdef REPORT_MOTOR_ONLINE_OFFLINE
        if (Online() != last_online)
        {
            const char* motor_name = name ?: "(unnamed)";
            if (Online())
            {
                elog_info("Motor", "Motor online: %s", motor_name);
            }
            else
            {
                elog_info("Motor", "Motor offline: %s", motor_name);
            }
        }
#endif
        last_online = Online();

        if (Working())
        {
            // 进入工作状态瞬间，清除控制状态
            if (!last_working)
            {
                control.Reset();
            }

            // 调用控制算法
            control.feedback = motor_feedback;
            control.Service(now_ms);

            // 执行软件限位
            if (motor_para.use_angle_limit)
            {
                AngleLimit();
            }

            // 驱动层执行控制
            driver.Control();
        }
        else
        {
            driver.StopControl();
        }

        last_working = Working();
    }

    static void MotorTask_Service_Wrapper(void* context)
    {
        auto* motor = (Motor*)context;
        motor->MotorTask_Service();
    }

    /**
     * @brief 更新反馈数据
     */
    void UpdateFeedback()
    {
        // 从驱动层获取原始反馈
        driver_feedback = driver.GetDriverFeedback();

        motor_feedback.online = driver_feedback.online;
        if (!driver_feedback.online)
            return;

        // 更新反馈编码器速度/角度
        motor_feedback.raw_encoder_angle = driver_feedback.raw_encoder_angle - motor_para.encoder_zero_pos;
        motor_feedback.encoder_angle = Math_Wrap_Angle_Deg_360(driver_feedback.encoder_angle - motor_para.encoder_zero_pos);
        motor_feedback.encoder_speed = driver_feedback.encoder_speed;

        // 更新反馈力矩
        motor_feedback.intensity = driver_feedback.intensity;
        motor_feedback.torque = driver_feedback.intensity * GetMotorTrait().torque_const;

        // 处理外部反馈
        float speed_use = motor_para.use_ext_speed_feedback ? ext_speed_feedback : motor_feedback.encoder_speed;
        float angle_use = motor_para.use_ext_angle_feedback ? ext_angle_feedback : motor_feedback.encoder_angle;

        // 更新反馈速度/角度
        motor_feedback.speed = speed_use / motor_para.reduction_rate;
        UpdateAngle(angle_use);

        // 调用滤波器
        if (!last_online)
            filter.Reset();
        filter.Filter(motor_feedback);
    }

    void UpdateAngle(float angle)
    {
        // 首次进入直接记录角度
        if (first_enter)
        {
            angle_last_read = angle;
            motor_feedback.angle = Math_Wrap_Angle_Deg(angle) / motor_para.reduction_rate;

            first_enter = false;
            return;
        }

        // 多圈角度计算
        float delta = angle - angle_last_read;
        if (delta > 180.0f)
            delta -= 360.0f;
        else if (delta < -180.0f)
            delta += 360.0f;

        motor_feedback.angle += delta / motor_para.reduction_rate;

        angle_last_read = angle;
    }

    /**
     * @brief 软件限位
     */
    void AngleLimit()
    {
        if (CONTROL_TYPE != MOTOR_INTENSITY_CONTROL)
            return;

        float L = motor_para.angle_limit_min, R = motor_para.angle_limit_max;
        float now = feedback.encoder_angle;

        // 判断是否在区间内
        bool within_limit = (L <= now && now <= R) || (L <= now - 360.0f && now - 360.0f <= R);
        if (within_limit)
            return;

        // 不在区间内
        // 计算到两端点的距离
        float dist_to_L = Math_Wrap_Angle_Deg_360(L - now);
        float dist_to_R = Math_Wrap_Angle_Deg_360(now - R);

        float intensity = driver.GetIntensity();
        if (dist_to_L < dist_to_R)  // 角度小于下限，只允许正向力矩
        {
            if (intensity < 0.0f)
            {
                driver.SetIntensity(0.0f);
            }
        }
        else  // 角度大于上限，只允许负向力矩
        {
            if (intensity > 0.0f)
            {
                driver.SetIntensity(0.0f);
            }
        }
    }

    void ParaCheck() const
    {
        // 编码器零点范围 [0, 360]
        assert(0.0f <= motor_para.encoder_zero_pos && motor_para.encoder_zero_pos <= 360.0f);

        assert(para.reduction_rate > 0.0f);

        assert(para.control_duration > 0);

        if (motor_para.use_angle_limit)
        {
            // 限位区间应当满足:
            // L, R ∈ [-360, 360]
            // 0 < R - L < 360
            assert(-360.0f <= motor_para.angle_limit_min && motor_para.angle_limit_min <= 360.0f);
            assert(-360.0f <= motor_para.angle_limit_max && motor_para.angle_limit_max <= 360.0f);
            assert(motor_para.angle_limit_min < motor_para.angle_limit_max);
            assert(motor_para.angle_limit_max - motor_para.angle_limit_min < 360.0f);
        }
    }

    void StrictParaCheck() const
    {
        if (motor_para.use_angle_limit)
        {
            // 软件限位仅在力矩控制模式下生效
            // 其他控制模式下软件限位将被忽略
            assert(CONTROL_TYPE == MOTOR_INTENSITY_CONTROL);
        }
    }
};

#endif  // MOTOR_H

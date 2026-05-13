#ifndef MOTOR_TASK_DJI_H
#define MOTOR_TASK_DJI_H

#include <stdint.h>

#include "CANTask.h"
#include "PIDTask.h"
#include "Motor_Para.h"

/**
 * @brief DJI 电机反馈数据
 */
typedef struct
{
    uint16_t raw_angle;  /**< 原始编码器读数，单位：tick */
    int16_t raw_speed;   /**< 原始转速反馈，单位：rpm */
    int16_t raw_current; /**< 原始电流反馈，单位：驱动器原始值 */
    uint8_t temperature; /**< 温度反馈，单位：摄氏度 */

    float angle_deg;      /**< 解算后的累计角度，单位：deg */
    float speed_rpm;      /**< 解算后的转速，单位：rpm */
    float torque_current; /**< 根据原始电流估算的等效扭矩，单位：N·m */
} MotorDjiFeedback_t;

/**
 * @brief DJI 电机控制目标
 */
typedef struct
{
    float target_angle; /**< 目标角度，单位：deg */
    float target_speed; /**< 目标速度，单位：rpm */
} MotorDjiTarget_t;

enum class MotorDjiCanID
{
    _0x1FF = 0,
    _0x200 = 1,
    _0x2FF = 2
};

/**
 * @brief DJI 电机组件
 * @details
 *          该类负责：
 *          1. 维护 DJI 电机状态
 *          2. 解析 CAN 反馈
 *          3. 执行速度环 / 位置环控制
 *          4. 打包输出控制量
 *
 *          该类不负责：
 *          1. CAN 总线调度
 *          2. RTOS 任务调度
 *          3. 上层业务状态机
 *
 *          @note
 *          当前版本只保留电机组件的基础功能，不在组件内部做速度或输出滤波。
 *          如需滤波，请在上层控制器或应用层自行处理。
 */
class Motor_DJI
{
public:
    /**
     * @brief 构造函数
     */
    Motor_DJI();

    /**
     * @brief 初始化 DJI 电机
     * @param _type 电机类型
     * @param _CAN_ID 电机逻辑 ID，推荐范围为 1~8
     * @param s_kp 速度环 P
     * @param s_ki 速度环 I
     * @param s_kd 速度环 D
     * @param a_kp 位置环 P
     * @param a_ki 位置环 I
     * @param a_kd 位置环 D
     */
    void Init(MotorType_e _type, uint16_t _CAN_ID, float s_kp, float s_ki, float s_kd, float a_kp, float a_ki, float a_kd);

    /**
     * @brief 使能或关闭位置环
     * @param enable 0 表示关闭，非 0 表示开启
     */
    void EnablePositionLoop(uint8_t enable);

    /**
     * @brief 将输出清零
     */
    void Setzeroputput();

    /**
     * @brief 电机控制更新
     * @details
     *          在固定周期控制循环中调用。
     *          若开启位置环，则采用位置环套速度环；
     *          若关闭位置环，则只运行速度环。
     */
    void Handle();

    /**
     * @brief 解析来自 CAN 总线的反馈数据
     * @param data 8 字节反馈数据
     */
    void RxFromCAN(uint8_t* data);

    uint8_t RegisterCan(CAN_Device_t* can_device, CanType_e bus);

    /**
     * @brief 将当前输出打包到 8 字节控制帧中
     * @param data 输出缓冲区
     * @note
     *          本函数只会写入当前电机对应的 2 个字节槽位，不会清空整个 8 字节缓冲区。
     *          如果要拼一个新的 DJI 控制帧，建议先调用 ClearTxFrame(data) 清零缓冲区，
     *          再依次对同一发送帧内的多个电机调用 PackData(data)。
     */
    void PackData(uint8_t* data);

    /**
     * @brief 清空一个 DJI 电机发送帧缓冲区
     * @param data 长度为 8 的发送缓冲区
     * @note
     *          推荐在开始拼装一帧新的 DJI 电机控制数据前先调用本函数。
     */
    static void ClearTxFrame(uint8_t* data);

    static uint32_t GetFeedbackRxId(MotorType_e type, uint16_t can_id);
    static uint32_t GetControlTxId(MotorType_e type, uint16_t can_id);
    static void BuildFeedbackFrame(uint16_t raw_angle, int16_t raw_speed, uint8_t* data);

public:
    MotorType_e type;  /**< 电机类型 */
    uint16_t CAN_ID;   /**< 电机逻辑 ID */
    float targetAngle; /**< 目标角度，单位：deg */
    float targetSpeed; /**< 目标速度，单位：rpm */
    float realAngle;   /**< 实际累计角度，单位：deg */
    float realSpeed;   /**< 实际速度，单位：rpm */
    float torqueConst; /**< 扭矩缩放系数，单位：N·m / raw_current_lsb */

    int16_t intensity; /**< 输出控制量，单位：驱动器控制原始值 */

    Class_PID speedPid; /**< 速度环 PID */
    Class_PID anglePid; /**< 位置环 PID */

    uint32_t rx_timeout_cnt; /**< 接收超时计数，单位：control tick */
    uint8_t is_safety_stop;  /**< 安全停机标志 */
    uint8_t enableAngleloop; /**< 位置环使能标志 */

    int everRx;          /**< 是否曾收到反馈 */
    int firstEnter;      /**< 是否首次进入反馈解算 */
    float lastRead;      /**< 上一次原始角度读数 */
    float reductionRate; /**< 减速比，单位：无量纲 */

    MotorDjiFeedback_t feedback; /**< 结构化反馈数据 */
    MotorDjiTarget_t target;     /**< 结构化目标数据 */

    bool reverseDirection = false; /**< 软件层面将电机反向 */

private:
    CAN_Device_t can_device;

private:
    /**
     * @brief 根据电机类型设置默认参数
     */
    void LoadMotorTypeDefaults();

    /**
     * @brief 更新累计角度解算
     * @param raw_angle 编码器原始角度
     */
    void UpdateAngle(uint16_t raw_angle);

    /**
     * @brief 将 target 结构体更新为 targetAngle / targetSpeed 的兼容镜像。
     */
    void SyncLegacyFields();

    /**
     * @brief 检查掉线与保护状态
     */
    void CheckProtection();

};

#endif  // MOTOR_TASK_DJI_H

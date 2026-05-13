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

/**
 * @brief DJI 电机
 */
class Motor_DJI
{
public:
    /**
     * @brief 构造函数
     */
    Motor_DJI()
    {
    }

    /**
     * @brief 初始化 DJI 电机
     * @param para 电机参数结构体
     */
    void Init(const Motor_Para_t& para);

    /**
     * @brief 将输出清零
     */
    void SetZeroOutput();

    /**
     * @brief 电机控制更新
     * @details 在固定周期控制循环中调用
     */
    void Handle();

    /**
     * @brief 解析来自 CAN 总线的反馈数据
     * @param data 8 字节反馈数据
     */
    void RxFromCAN(uint8_t* data);

    static uint32_t GetFeedbackRxId(MotorType_e type, uint16_t can_id);
    static uint32_t GetControlTxId(MotorType_e type, uint16_t can_id);

public:
    /**** 电机通信设置 ****/
    uint16_t motor_id = 0;            // 电调ID (1~8，非CAN ID)
    CanType_e can_type = CAN_TYPE_1;  // 所在总线

    /**** 电机自身参数设置 ****/
    MotorType_e motor_type = DJI_3508;  // 电机型号
    float reductionRate = 1.0f;         // 减速比
    float torqueConst = 1.0f;           // 扭矩缩放系数，单位：N·m / raw_current_lsb
    bool reverse_direction = false;     // 软件层面将电机反向

    /**** 控制模式设置 ****/
    uint8_t enable_speedloop = false;     // 速度环使能标志
    uint8_t enable_angleloop = false;     // 位置环使能标志
    bool use_ext_speed_feedback = false;  // 是否使用外部速度反馈
    bool use_ext_angle_feedback = false;  // 是否使用外部角度反馈

    /**** 控制目标设置 ****/
    float targetAngle = 0.0f;   // 目标角度 (deg, 多圈)
    float targetSpeed = 0.0f;   // 目标速度 (rpm)
    MotorDjiTarget_t target{};  // 结构化目标数据

    float intensity_compensate = 0.0f;  // 输出电流补偿
    float speed_compensate = 0.0f;      // 速度补偿 (rpm)

    /**** 外部反馈传入 ****/
    float ext_speed_feedback = 0.0f;  // 外部速度反馈值 (rpm)
    float ext_angle_feedback = 0.0f;  // 外部角度反馈值 (deg, 0~360)

    /**** 控制反馈数据 ****/
    float realAngle = 0.0f;         // 实际累计角度 (deg, 多圈)
    float realSpeed = 0.0f;         // 实际速度 (rpm)
    MotorDjiFeedback_t feedback{};  // 结构化反馈数据
    int16_t intensity = 0;          // 输出控制量，单位：驱动器控制原始值

    /**** 状态反馈数据 ****/
    int everRx = false;              // 是否曾收到反馈
    uint32_t rx_timeout_cnt = 0;     // 接收超时计数 (tick)
    uint8_t is_safety_stop = false;  // 安全停机标志

private:
    CAN_Device_t can_device{};  // 电机CAN设备对象

    int firstEnter = true;  // 是否首次进入反馈解算
    float lastRead = 0.0f;  // 上一次原始角度读数

    Class_PID speedPid{};  // 速度环 PID
    Class_PID anglePid{};  // 位置环 PID

    bool last_enable_angleloop = false;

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

public:
    static Motor_DJI* motors[CAN_BUS_NUM][12];         // 全局电机注册表
    static bool motor_exists[CAN_BUS_NUM][3];          // 各CAN控制帧是否有电机需要控制
    static bool motor_conflict;                        // 是否存在电机ID冲突
    static uint8_t control_frames[CAN_BUS_NUM][3][8];  // 构造的电机控制帧

    static bool force_stop;  // 全局电机急停标志

    static void Static_Init();  // 初始化静态成员

    static void Service_MotorControl();  // 构造&发送电机控制帧

private:
    static void MakeControlFrames();
    static void SendControlFrames();

    static void RegisterMotor(Motor_DJI* motor, CanType_e bus, uint16_t feedback_id);
};

#endif  // MOTOR_TASK_DJI_H

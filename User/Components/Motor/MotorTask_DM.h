#ifndef MOTOR_TASK_DM_H
#define MOTOR_TASK_DM_H

#include <stdint.h>
#include <string.h>

#include "CANTask.h"

/**
 * @file MotorTask_DM.h
 * @brief 达妙电机协议驱动组件。
 *
 * @details
 * 这个组件用于对接达妙电机 / 驱动器的 CAN 控制协议。
 *
 * 当前设计定位是“协议层组件”，它负责：
 * - 保存电机配置与当前目标值
 * - 按达妙协议打包控制帧
 * - 解析达妙反馈帧
 * - 生成使能 / 失能 / 清错 / 保存零点 / 参数读写命令
 * - 提供基本掉线与过温保护
 *
 * 它不负责：
 * - 业务状态机
 * - 上层模式调度
 * - RTOS 任务创建
 * - 本地 PID 闭环控制
 *
 * @note
 * 达妙电机和 DJI 电机的一个重要区别是：
 * 达妙驱动器内部本身就支持 MIT / 位置速度 / 速度 / 力位混控等模式，
 * 因此本组件的主要职责是“发协议命令”，而不是像 DJI 那样一定要在本地先算出最终电流。
 *
 * @section concept 核心概念
 *
 * 达妙电机使用时要分清两个 ID：
 *
 * 1. `CAN_ID`
 *    这是电机接收控制命令时使用的 ID。
 *    不同模式下发送帧 ID 分别为：
 *    - MIT 模式：`0x000 + CAN_ID`
 *    - 位置速度模式：`0x100 + CAN_ID`
 *    - 速度模式：`0x200 + CAN_ID`
 *    - 力位混控模式：`0x300 + CAN_ID`
 *
 * 2. `MasterID`
 *    这是电机反馈帧发出来时使用的 ID。
 *    在注册 CANTask 接收回调时，应使用 `MasterID` 作为 `rx_id`。
 *
 * @section usage 最小使用流程
 *
 * 以速度模式为例：
 *
 * @code
 * static Motor_DM fric_motor;
 * static CAN_Device_t fric_can;
 *
 * static void DM_RxCallback(void *device, const CAN_Frame_t *frame)
 * {
 *     Motor_DM *motor = (Motor_DM *)device;
 *     motor->RxFromCAN((uint8_t *)frame->data);
 * }
 *
 * static void DM_OfflineCallback(void *device)
 * {
 *     Motor_DM *motor = (Motor_DM *)device;
 *     motor->SetZeroOutput();
 * }
 *
 * void DM_AppInit(void)
 * {
 *     fric_motor.InitDM(DM_Motor_SPD, 0, 5, 0.0f, 0.0f, 0.0f);
 *
 *     memset(&fric_can, 0, sizeof(fric_can));
 *     fric_can.bus = CAN_TYPE_1;
 *     fric_can.rx_id = fric_motor.MasterID;
 *     fric_can.device_ptr = &fric_motor;
 *     fric_can.rx_callback = DM_RxCallback;
 *     fric_can.offline_callback = DM_OfflineCallback;
 *     fric_can.offline_timeout_ms = 20U;
 *     CAN_RegisterDevice(&fric_can);
 * }
 *
 * void DM_ControlLoop(void)
 * {
 *     uint8_t tx_data[8] = {0};
 *
 *     fric_motor.targetSpeed = 20.0f;     // 单位 rad/s
 *     fric_motor.Handle();                // 生成当前模式对应的控制帧
 *     fric_motor.PackData(tx_data);       // 拷贝到发送缓冲区
 *
 *     CAN_SendFrame(CAN_TYPE_1,
 *                   fric_motor.CAN_ID_Tx,
 *                   0U,
 *                   tx_data,
 *                   fric_motor.tx_len);
 * }
 * @endcode
 *
 * @section command 常见命令发送方式
 *
 * 使能：
 * @code
 * uint8_t tx_data[8];
 * fric_motor.CmdEnable();
 * fric_motor.PackData(tx_data);
 * CAN_SendFrame(CAN_TYPE_1, fric_motor.CAN_ID_Tx, 0U, tx_data, fric_motor.tx_len);
 * @endcode
 *
 * 清除错误：
 * @code
 * fric_motor.CmdClearError();
 * fric_motor.PackData(tx_data);
 * CAN_SendFrame(CAN_TYPE_1, fric_motor.CAN_ID_Tx, 0U, tx_data, fric_motor.tx_len);
 * @endcode
 *
 * @warning
 * 不要把达妙电机长期当成“固定 tx_id 的普通设备”去使用 `CAN_SendDevice()`。
 * 因为 `CAN_ID_Tx` 会随着当前模式和命令类型变化。
 * 更稳妥的发法是始终显式使用：
 * `CAN_SendFrame(bus, motor.CAN_ID_Tx, 0, data, motor.tx_len);`
 */

/** @brief 达妙 MIT 模式帧 ID 偏移。 */
#define DM_MIT_MODE 0x000U

/** @brief 达妙位置速度模式帧 ID 偏移。 */
#define DM_POS_MODE 0x100U

/** @brief 达妙速度模式帧 ID 偏移。 */
#define DM_SPD_MODE 0x200U

/** @brief 达妙力位混控模式帧 ID 偏移。 */
#define DM_FPV_MODE 0x300U

/**
 * @brief 达妙控制模式枚举。
 *
 * @details
 * 取值与说明书中的控制模式编码保持一致：
 * - 1: MIT
 * - 2: 位置速度
 * - 3: 速度
 * - 4: 力位混控
 */
typedef enum
{
    DM_Motor_MIT = 1, /**< MIT 模式。 */
    DM_Motor_POS = 2, /**< 位置速度模式。 */
    DM_Motor_SPD = 3, /**< 速度模式。 */
    DM_Motor_FPV = 4, /**< 力位混控模式。 */
} DM_Motor_Mode;

/**
 * @brief 达妙可通过 CAN 读写的常用参数寄存器地址。
 *
 * @note
 * 这里只列出了当前最常用的一部分参数。
 * 如果后续需要更多寄存器，可以继续往这里补。
 */
typedef enum
{
    DM_RID_UV_VALUE = 0x00,  /**< 低压保护值。 */
    DM_RID_KT_VALUE = 0x01,  /**< 扭矩系数。 */
    DM_RID_OT_VALUE = 0x02,  /**< 过温保护值。 */
    DM_RID_OC_VALUE = 0x03,  /**< 过流保护值。 */
    DM_RID_ACC = 0x04,       /**< 加速度。 */
    DM_RID_DEC = 0x05,       /**< 减速度。 */
    DM_RID_MAX_SPD = 0x06,   /**< 最大速度。 */
    DM_RID_MST_ID = 0x07,    /**< 反馈 ID。 */
    DM_RID_ESC_ID = 0x08,    /**< 接收 ID。 */
    DM_RID_TIMEOUT = 0x09,   /**< 通讯超时时间。 */
    DM_RID_CTRL_MODE = 0x0A, /**< 控制模式。 */
    DM_RID_PMAX = 0x15,      /**< MIT 位置映射范围。 */
    DM_RID_VMAX = 0x16,      /**< MIT 速度映射范围。 */
    DM_RID_TMAX = 0x17,      /**< MIT 扭矩映射范围。 */
    DM_RID_CAN_BR = 0x23,    /**< CAN 波特率代码。 */
    DM_RID_P_M = 0x50,       /**< 电机当前位置。 */
    DM_RID_XOUT = 0x51,      /**< 输出轴位置。 */
} DM_ParamId;

/**
 * @brief 达妙 MIT 模式映射范围和 Kp/Kd 映射范围。
 *
 * @details
 * 其中：
 * - p_max / v_max / t_max 对应说明书中的 PMAX / VMAX / TMAX
 * - kp_min / kp_max / kd_min / kd_max 对应 MIT 模式下固定范围
 */
typedef struct
{
    float p_max;  /**< 位置映射范围，单位 rad。 */
    float v_max;  /**< 速度映射范围，单位 rad/s。 */
    float t_max;  /**< 扭矩映射范围，单位 Nm。 */
    float kp_min; /**< MIT Kp 最小值。 */
    float kp_max; /**< MIT Kp 最大值。 */
    float kd_min; /**< MIT Kd 最小值。 */
    float kd_max; /**< MIT Kd 最大值。 */
} MotorDmLimits_t;

/**
 * @brief 达妙电机状态数据。
 */
typedef struct
{
    uint8_t state;      /**< 当前状态 / 错误码原始值。 */
    uint8_t error_code; /**< 当前错误码。 */
    float mos_temp;     /**< MOS 温度，单位 ℃。 */
    float coil_temp;    /**< 线圈温度，单位 ℃。 */
} MotorDmStatus_t;

/**
 * @brief 达妙结构化反馈数据。
 */
typedef struct
{
    uint8_t motor_id;  /**< 反馈帧中的电机 ID 低位字段。 */
    float angle_deg;   /**< 输出轴角度，单位 deg。 */
    float speed_rad_s; /**< 输出轴速度，单位 rad/s。 */
    float torque_nm;   /**< 输出轴扭矩，单位 Nm。 */
} MotorDmFeedback_t;

/**
 * @brief 达妙结构化目标数据。
 */
typedef struct
{
    float target_angle;  /**< 目标角度，单位 deg。 */
    float target_speed;  /**< 目标速度，单位 rad/s。 */
    float target_torque; /**< 目标扭矩，单位 Nm。 */
} MotorDmTarget_t;

/**
 * @brief 达妙电机协议组件。
 *
 * @details
 * 该类尽量保持和 `Motor_DJI` 相似的外部使用方式：
 * - 有 `Init()`
 * - 有 `Handle()`
 * - 有 `RxFromCAN()`
 * - 有 `PackData()`
 * - 有 `targetAngle / targetSpeed / realAngle / realSpeed` 这些兼容字段
 *
 * 但与 `Motor_DJI` 不同的是：
 * - `Motor_DJI::Handle()` 会在本地算 PID，得到最终输出电流
 * - `Motor_DM::Handle()` 主要是根据当前模式和目标值打包协议帧
 *
 * @note
 * 如果你已经在上层决定了目标位置 / 速度 / MIT 参数，
 * 那么通常只需要：
 * 1. 写目标值
 * 2. 调 `Handle()`
 * 3. 调 `PackData()`
 * 4. 发 `CAN_ID_Tx`
 */
class Motor_DM
{
public:
    /**
     * @brief 构造函数。
     *
     * @details
     * 仅做默认值初始化，不进行硬件通信。
     */
    Motor_DM();

    /**
     * @brief 初始化达妙电机。
     *
     * @param _mode 初始控制模式。
     * @param _master_id 反馈帧 ID。
     * @param _can_id 接收控制命令的 ID。
     *
     * @details
     * 这是最基础的初始化接口。
     * 如果你只是想用位置模式 / 速度模式，通常这个接口就够了。
     */
    void Init(DM_Motor_Mode _mode, uint16_t _master_id, uint16_t _can_id);

    /**
     * @brief 兼容老框架风格的初始化接口。
     *
     * @param _mode 初始控制模式。
     * @param _master_id 反馈帧 ID。
     * @param _can_id 接收控制命令的 ID。
     * @param mit_kp_init MIT 模式下初始 Kp。
     * @param mit_kd_init MIT 模式下初始 Kd。
     * @param mit_torque_init MIT 模式下初始扭矩前馈。
     *
     * @note
     */
    void InitDM(DM_Motor_Mode _mode, uint16_t _master_id, uint16_t _can_id, float mit_kp_init, float mit_kd_init, float mit_torque_init)
    {
        Init(_mode, _master_id, _can_id);
        SetMitControl(mit_kp_init, mit_kd_init, mit_torque_init);
    }

    /**
     * @brief 切换控制模式。
     *
     * @param _mode 新模式。
     *
     * @details
     * 此函数只改变本地组件的打包模式，不会自动向电机写寄存器切换模式。
     * 如果你想真正修改驱动器内部模式，应结合 `CmdWriteParam(DM_RID_CTRL_MODE, ...)` 使用。
     */
    void SetMode(DM_Motor_Mode _mode);

    /**
     * @brief 设置 MIT 模式使用的 Kp、Kd 和扭矩前馈。
     *
     * @param kp MIT 模式的 Kp。
     * @param kd MIT 模式的 Kd。
     * @param torque_ff MIT 模式的扭矩前馈，单位 Nm。
     */
    void SetMitControl(float kp, float kd, float torque_ff);

    /**
     * @brief 设置 MIT 模式的映射范围。
     *
     * @param p_max 位置映射范围，单位 rad。
     * @param v_max 速度映射范围，单位 rad/s。
     * @param t_max 扭矩映射范围，单位 Nm。
     *
     * @details
     * 建议这些值和电机内部参数 PMAX / VMAX / TMAX 保持一致。
     */
    void SetMitLimits(float p_max, float v_max, float t_max);

    /**
     * @brief 位置环使能标志接口。
     *
     * @param enable 非 0 表示使能，0 表示关闭。
     *
     * @note
     * 目前本组件不在本地做位置环计算，这个标志主要为保持接口兼容预留。
     */
    void EnablePositionLoop(uint8_t enable);

    /**
     * @brief 位置环使能接口。
     *
     * @param enable true 使能，false 关闭。
     */
    void EnablePositionControl(bool enable)
    {
        EnablePositionLoop(enable ? 1U : 0U);
    }

    /**
     * @brief 清零当前输出目标。
     *
     * @details
     * 该函数不会直接发命令，只会把本地缓存的目标量清零，并同步到发送缓冲区。
     */
    void SetZeroOutput();

    /**
     * @brief 根据当前模式和目标值生成控制帧。
     *
     * @details
     * 调用后会更新：
     * - `CAN_ID_Tx`
     * - `tx_len`
     * - `tx_data`
     *
     * 典型调用顺序：
     * 1. 先写 `targetAngle` / `targetSpeed` / `targetTorque`
     * 2. 调 `Handle()`
     * 3. 调 `PackData()`
     * 4. 用 `CAN_SendFrame()` 发出去
     */
    void Handle();

    /**
     * @brief 解析达妙反馈帧。
     *
     * @param data 指向 8 字节反馈数据的指针。
     *
     * @details
     * 会更新：
     * - `feedback`
     * - `status`
     * - `realAngle / realSpeed / realTorque`
     * - 在线状态相关计数
     */
    void RxFromCAN(uint8_t* data);

    uint8_t RegisterCan(CAN_Device_t* can_device, CanType_e bus);

    /**
     * @brief 拷贝当前待发送帧到外部缓冲区。
     *
     * @param data 外部发送缓冲区，长度至少 8 字节。
     */
    void PackData(uint8_t* data);

    /**
     * @brief 生成使能命令。
     */
    void CmdEnable();

    /**
     * @brief 生成失能命令。
     */
    void CmdDisable();

    /**
     * @brief 生成保存当前位置为零点的命令。
     */
    void CmdSaveZero();

    /**
     * @brief 生成清除错误命令。
     */
    void CmdClearError();

    /**
     * @brief 生成保存参数到 Flash 的命令。
     *
     * @note
     * 该命令要求电机处于失能状态，并且 Flash 擦写次数有限，不应频繁发送。
     */
    void CmdStoreParams();

    /**
     * @brief 生成读取参数命令。
     *
     * @param rid 需要读取的寄存器地址。
     */
    void CmdReadParam(DM_ParamId rid);

    /**
     * @brief 生成写入浮点参数命令。
     *
     * @param rid 目标寄存器地址。
     * @param value 要写入的浮点数值。
     */
    void CmdWriteParam(DM_ParamId rid, float value);

    /**
     * @brief 生成写入整型参数命令。
     *
     * @param rid 目标寄存器地址。
     * @param value 要写入的整型数值。
     */
    void CmdWriteParam(DM_ParamId rid, uint32_t value);

    /**
     * @brief 使能。
     */
    void Cmd_Enable()
    {
        CmdEnable();
    }

    /**
     * @brief 失能。
     */
    void Cmd_Disable()
    {
        CmdDisable();
    }

    /**
     * @brief 保存零点。
     */
    void Cmd_SaveZero()
    {
        CmdSaveZero();
    }

    /**
     * @brief 清错。
     */
    void Cmd_ClearErr()
    {
        CmdClearError();
    }

    /**
     * @brief 清空一个发送缓冲区。
     *
     * @param data 8 字节缓冲区。
     */
    static void ClearTxFrame(uint8_t* data);

public:
    DM_Motor_Mode mode; /**< 当前模式。 */
    uint16_t MasterID;  /**< 反馈帧 ID。 */
    uint16_t CAN_ID;    /**< 接收控制命令的基础 ID。 */
    uint16_t CAN_ID_Tx; /**< 当前待发送帧实际使用的 ID。 */

    uint8_t tx_len;     /**< 当前待发送帧实际长度。 */
    uint8_t tx_data[8]; /**< 当前待发送帧缓存。 */

    float targetAngle;  /**< 目标角度，单位 deg。 */
    float targetSpeed;  /**< 目标速度，单位 rad/s。 */
    float targetTorque; /**< 目标扭矩，单位 Nm。 */
    float realAngle;    /**< 实际角度，单位 deg。 */
    float realSpeed;    /**< 实际速度，单位 rad/s。 */
    float realTorque;   /**< 实际扭矩，单位 Nm。 */

    float mit_kp;        /**< MIT 模式 Kp。 */
    float mit_kd;        /**< MIT 模式 Kd。 */
    float mit_torque_ff; /**< MIT 模式扭矩前馈。 */

    uint32_t rx_timeout_cnt; /**< 接收超时计数。 */
    uint8_t is_safety_stop;  /**< 保护停止标志。 */
    uint8_t enableAngleloop; /**< 位置环使能标志，仅做兼容保留。 */
    int everRx;              /**< 是否收到过反馈。 */

    MotorDmLimits_t limits;     /**< MIT 映射范围配置。 */
    MotorDmStatus_t status;     /**< 电机状态。 */
    MotorDmFeedback_t feedback; /**< 结构化反馈。 */
    MotorDmTarget_t target;     /**< 结构化目标。 */

    bool reverseDirection = false; /**< 软件层面将电机反向 */

private:
    /**
     * @brief 浮点 / 整型共用的 4 字节转换联合体。
     */
    union DmDataUnion
    {
        float f_val;
        uint32_t u32_val;
        uint8_t bytes[4];
    };

    /**
     * @brief 把浮点数映射成指定位宽无符号整数。
     */
    int FloatToUint(float x, float x_min, float x_max, int bits) const;

    /**
     * @brief 把指定位宽无符号整数还原成浮点数。
     */
    float UintToFloat(int x_int, float x_min, float x_max, int bits) const;

    /**
     * @brief 加载默认映射范围。
     */
    void LoadDefaultLimits();

    /**
     * @brief 根据当前模式刷新 `CAN_ID_Tx` 和 `tx_len`。
     */
    void UpdateTxIdForMode();

    /**
     * @brief 按 MIT 模式打包发送帧。
     */
    void BuildMitFrame();

    /**
     * @brief 按位置速度模式打包发送帧。
     */
    void BuildPosFrame();

    /**
     * @brief 按速度模式打包发送帧。
     */
    void BuildSpdFrame();

    /**
     * @brief 按力位混控模式打包发送帧。
     */
    void BuildFpvFrame();

    /**
     * @brief 生成 FC / FD / FE / FB 这类通用控制命令帧。
     */
    void BuildCommandFrame(uint8_t last_byte);

    /**
     * @brief 生成 0x33 / 0x55 这类配置读写帧。
     */
    void BuildConfigFrame(uint8_t cmd, uint8_t rid, const uint8_t* payload);

    /**
     * @brief 同步兼容字段到结构化字段。
     */
    void SyncLegacyFields();

    /**
     * @brief 把兼容字段同步回结构化目标字段。
     */
    void SyncTargetFromLegacyFields();

    /**
     * @brief 检查掉线和过温保护。
     */
    void CheckProtection();
};

#endif  // MOTOR_TASK_DM_H

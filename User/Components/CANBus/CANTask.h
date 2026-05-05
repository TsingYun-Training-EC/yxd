#ifndef CAN_TASK_H
#define CAN_TASK_H

#include "fdcan.h"

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * @file CANTask.h
 * @brief 工程统一的 CAN/FDCAN 设备管理接口。
 *
 * @details
 * 这是一个面向 RTOS 场景设计的 CAN 总线管理模块。
 *
 * 和“裸机式 CAN 写法”相比，这个版本的核心区别是：
 * - 接收中断里只负责尽快取出硬件 FIFO 数据并压入软件队列
 * - 真正的协议分发在任务上下文中执行
 * - 发送路径带总线互斥，避免多个任务同时抢占同一路 FDCAN
 * - BusOff 恢复也放到任务上下文中处理
 *
 * 这样做的好处是：
 * - ISR 更短，更符合 RTOS 架构
 * - 电机驱动、板间通信等设备回调不直接运行在中断中
 * - 多任务环境下发送更安全
 * - 模块职责更清晰，后续扩展更稳定
 *
 * 本模块负责：
 * - 初始化 FDCAN 外设
 * - 管理设备注册表
 * - 从 ISR 向软件队列转移接收帧
 * - 在任务上下文中分发接收帧
 * - 统一发送经典 CAN 帧
 * - 设备离线检测
 * - BusOff 恢复调度
 *
 * 本模块不负责：
 * - 解析 DM / DJI / 超电等具体协议
 * - 设备控制算法
 * - 业务状态机
 *
 * 推荐使用流程：
 * 1. 系统启动时调用 CAN_Init()
 * 2. 初始化每个设备对应的 CAN_Device_t
 * 3. 调用 CAN_RegisterDevice() 注册设备
 * 4. 在你自己的 RTOS 任务中周期性调用 CAN_Service()
 * 5. 业务模块通过 CAN_SendFrame() 或 CAN_SendDevice() 发送数据
 *
 * @note
 * 本模块不主动帮你创建任务，也不绑定你的任务模型。
 * 它只提供“适合在 RTOS 任务中调用的服务接口”。
 * 这样更适合从裸机框架迁移到新的 RTOS 框架时，保留你自己的任务划分。
 *
 * 设备注册与收发示例：
 * @code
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
 * static Motor_DM dm_motor;
 * static CAN_Device_t dm_can_device;
 *
 * void App_Init(void)
 * {
 *     CAN_Init();
 *
 *     memset(&dm_can_device, 0, sizeof(dm_can_device));
 *     dm_can_device.bus = CAN_TYPE_1;
 *     dm_can_device.rx_id = 0x11;
 *     dm_can_device.tx_id = 0x11;
 *     dm_can_device.is_ext = 0U;
 *     dm_can_device.device_ptr = &dm_motor;
 *     dm_can_device.rx_callback = DM_RxCallback;
 *     dm_can_device.offline_callback = DM_OfflineCallback;
 *     dm_can_device.offline_timeout_ms = 20U;
 *
 *     CAN_RegisterDevice(&dm_can_device);
 * }
 *
 * void Motor_Task(void *argument)
 * {
 *     uint8_t tx_data[8];
 *
 *     for (;;)
 *     {
 *         CAN_Service(1U);
 *         dm_motor.Handle();
 *         dm_motor.BuildCommand(tx_data);
 *         CAN_SendDevice(&dm_can_device, tx_data, 8);
 *         osDelay(1);
 *     }
 * }
 * @endcode
 */

/**
 * @brief 最多允许同时注册的 CAN 设备数量。
 */
#define CAN_DEVICE_MAX 20U

/**
 * @brief 当前工程使用的 CAN 总线数量。
 */
#define CAN_BUS_NUM 3U

/**
 * @brief 注册失败时返回的无效槽位编号。
 */
#define CAN_INVALID_INDEX 0xFFU

/**
 * @brief CAN 接收软件队列长度。
 *
 * @details
 * 中断收到的数据会先进入这个队列，再由 CAN_Service() 在任务上下文中分发。
 */
#define CAN_RX_QUEUE_LENGTH 32U

/**
 * @brief 发送互斥锁等待超时时间，单位 ms。
 */
#define CAN_TX_MUTEX_TIMEOUT_MS 2U

    /**
     * @brief 上层使用的逻辑 CAN 通道编号。
     */
    typedef enum
    {
        CAN_TYPE_1 = 0, /**< 逻辑总线 1，对应 hfdcan1。 */
        CAN_TYPE_2 = 1, /**< 逻辑总线 2，对应 hfdcan2。 */
        CAN_TYPE_3 = 2  /**< 逻辑总线 3，对应 hfdcan3。 */
    } CanType_e;

     CanType_e CAN_ChannelToType(uint8_t channel);

    /**
     * @brief 统一的接收帧结构体。
     *
     * @details
     * 这是软件层用来传递 CAN 帧的统一格式。
     * ISR 从硬件 FIFO 取出一帧后，会整理成这个结构体并压入软件队列。
     * 后续由 CAN_Service() 在任务上下文中分发。
     */
    typedef struct
    {
        CanType_e bus;   /**< 来源总线。 */
        uint32_t id;     /**< 标准 ID 或扩展 ID。 */
        uint8_t is_ext;  /**< 0 表示标准帧，1 表示扩展帧。 */
        uint8_t dlc;     /**< 数据长度，单位字节。 */
        uint8_t data[8]; /**< 经典 CAN 数据区。 */
    } CAN_Frame_t;

    /**
     * @brief 设备接收回调函数类型。
     *
     * @param device 注册时传入的设备对象指针。
     * @param frame 当前收到并整理好的 CAN 帧。
     *
     * @note
     * 这个回调运行在任务上下文中，而不是中断上下文中。
     */
    typedef void (*CAN_RxCallback_t)(void* device, const CAN_Frame_t* frame);

    /**
     * @brief 设备离线回调函数类型。
     *
     * @param device 注册时传入的设备对象指针。
     */
    typedef void (*CAN_OfflineCallback_t)(void* device);

    /**
     * @brief 通用 CAN 设备注册结构体。
     *
     * @details
     * 这个结构体描述一个逻辑 CAN 设备的基本信息，
     * CANTask 通过它来完成匹配、分发、发送和在线检测。
     */
    typedef struct
    {
        uint8_t enable; /**< 条目是否启用。 */
        uint8_t online; /**< 设备当前是否在线。 */

        CanType_e bus;  /**< 所在总线。 */
        uint32_t rx_id; /**< 接收 ID。 */
        uint32_t tx_id; /**< 发送 ID。 */
        uint8_t is_ext; /**< 帧类型：0 标准帧，1 扩展帧。 */

        void* device_ptr;                       /**< 指向具体设备对象。 */
        CAN_RxCallback_t rx_callback;           /**< 接收回调。 */
        CAN_OfflineCallback_t offline_callback; /**< 离线回调。 */

        uint32_t last_rx_tick;       /**< 最近一次收到该设备数据的时间戳。 */
        uint32_t offline_timeout_ms; /**< 离线判定超时时间，单位 ms。 */
    } CAN_Device_t;

    /**
     * @brief 初始化 CAN 管理模块。
     *
     * @retval 1 初始化成功。
     * @retval 0 初始化失败。
     *
     * @details
     * 本函数会完成：
     * - 创建设备收发所需的软件队列和互斥锁
     * - 清空内部设备表
     * - 配置 3 路 FDCAN
     * - 启动接收和错误通知
     *
     * @note
     * 这个函数应在启动 CAN 相关任务之前调用。
     */
    uint8_t CAN_Init(void);

    /**
     * @brief 注册一个设备到 CAN 设备表中。
     *
     * @param device 指向上层填写好的 CAN_Device_t。
     *
     * @retval CAN_INVALID_INDEX 注册失败。
     * @retval 其他值 注册成功，对应内部槽位编号。
     */
    uint8_t CAN_RegisterDevice(CAN_Device_t* device);

    /**
     * @brief 从设备表中注销一个设备。
     *
     * @param device 指向之前已注册的 CAN_Device_t。
     */
    void CAN_UnregisterDevice(CAN_Device_t* device);

    /**
     * @brief 发送一帧经典 CAN 数据。
     *
     * @param bus 发送总线。
     * @param id 发送 ID。
     * @param is_ext 帧类型：0 标准帧，1 扩展帧。
     * @param data 指向发送数据区。
     * @param len 数据长度，必须在 [0, 8]。
     *
     * @retval 1 发送成功写入 FDCAN TX FIFO。
     * @retval 0 发送失败。
     *
     * @details
     * 在 RTOS 环境下，这个函数会对对应总线加互斥锁，
     * 以避免多个任务同时操作同一路 FDCAN。
     *
     * @warning
     * 这个函数面向任务上下文使用，不建议在 ISR 中调用。
     */
    uint8_t CAN_SendFrame(CanType_e bus, uint32_t id, uint8_t is_ext, const uint8_t* data, uint8_t len);

    /**
     * @brief 使用设备默认配置发送一帧经典 CAN 数据。
     *
     * @param device 指向一个设备描述结构体。
     * @param data 指向发送数据区。
     * @param len 数据长度，必须在 [0, 8]。
     *
     * @retval 1 发送成功。
     * @retval 0 发送失败。
     */
    uint8_t CAN_SendDevice(const CAN_Device_t* device, const uint8_t* data, uint8_t len);

    /**
     * @brief 在任务上下文中执行一次 CAN 服务处理。
     *
     * @param wait_ms
     * 等待接收队列数据的最长阻塞时间，单位 ms。
     * 传 0 表示不阻塞，立即返回。
     *
     * @details
     * 这个函数适合放在你自己的 RTOS 任务循环里调用。
     * 单次调用会完成：
     * - 从接收软件队列中取出并分发一批 CAN 帧
     * - 处理待恢复的 BusOff 总线
     * - 检查设备离线状态
     *
     * 推荐使用方式：
     * @code
     * void MyCanTask(void *argument)
     * {
     *     for (;;)
     *     {
     *         CAN_Service(1U);
     *     }
     * }
     * @endcode
     */
    void CAN_Service(uint32_t wait_ms);

    /**
     * @brief 查询设备当前是否在线。
     *
     * @param device 指向一个 CAN_Device_t。
     *
     * @retval 1 在线。
     * @retval 0 离线或参数无效。
     */
    uint8_t CAN_IsDeviceOnline(const CAN_Device_t* device);

#ifdef __cplusplus
}
#endif

#endif  // CAN_TASK_H

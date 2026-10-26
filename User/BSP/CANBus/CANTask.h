#ifndef CAN_TASK_H
#define CAN_TASK_H

#include "fdcan.h"

#include <stdint.h>
#include <string.h>
#include "CAN_Para.h"
#include "CAN_Config.h"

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
 * - 按用途配置发送经典 CAN / CAN FD 帧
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
 * 3. 经典通用设备使用 CAN_RegisterDevice()，DM/BoardLink 使用带角色的扩展注册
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
 *     if (!CAN_Init()) Error_Handler();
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
 *     CAN_RegisterDeviceEx(&dm_can_device, CAN_DEVICE_ROLE_DM);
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

    CanType_e CAN_ChannelToType(uint8_t channel);

    /**
     * @brief 统一的接收帧结构体。
     *
     * @details
     * 这是旧版兼容短帧格式，也用于 FD 达妙的 8 字节协议数据。
     * ISR 在内部队列保存格式和时间元数据；分发短帧时通过本结构调用旧回调。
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

    /** @brief 新设备角色；旁表存储，不改变 CAN_Device_t 布局。 */
    typedef enum
    {
        CAN_DEVICE_ROLE_GENERIC = 0,
        CAN_DEVICE_ROLE_DM,
        CAN_DEVICE_ROLE_BOARDLINK
    } CAN_DeviceRole_e;

    /** @brief 长帧及接收元数据。dlc 仍为字节数，不能填 HAL DLC 编码。 */
    typedef struct
    {
        CanType_e bus;
        uint32_t id;
        uint8_t is_ext;
        uint8_t dlc;
        uint8_t data[64];
        uint8_t is_fd;
        uint8_t brs;
        uint32_t rx_tick;
    } CAN_FrameEx_t;
    /** @brief CANTask 上下文回调；frame 仅在回调期间有效，禁止阻塞。 */
    typedef void (*CAN_RxCallbackEx_t)(void* device, const CAN_FrameEx_t* frame);

    /** @brief Init 注册角色；Task 可注册/注销，但对象须存活到分发结束。
     * @details 注册后不得直接修改 bus/ID/回调。先停止使用并注销，再重新注册。
     * rx_length 为 0 时不额外约束长度；非零时仅接受该长度。
     * 达妙固定校验标准 ID 和 8 字节；旧回调永远不会收到截断的长帧。
     * 返回槽位或 CAN_INVALID_INDEX。可选扩展回调与旧回调不能同时设置。
     */
#ifdef __cplusplus
    uint8_t CAN_RegisterDeviceEx(CAN_Device_t* device, CAN_DeviceRole_e role, CAN_RxCallbackEx_t callback = nullptr, uint8_t rx_length = 0);
#else
uint8_t CAN_RegisterDeviceEx(CAN_Device_t* device, CAN_DeviceRole_e role, CAN_RxCallbackEx_t callback, uint8_t rx_length);
#endif
    /** @brief Task 非等待发送。成功仅表示写入硬件 FIFO；失败由调用者重试/覆盖。
     * @attention 不允许在 ISR 或临界区中调用。Frame 接口仅用于经典总线。
     */
    uint8_t CAN_TrySendFrame(CanType_e bus, uint32_t id, uint8_t is_ext, const uint8_t* data, uint8_t len);
    /** @brief 与 CAN_SendDevice 相同的格式选择，仅锁等待为零；不隐式补齐载荷。 */
    uint8_t CAN_TrySendDevice(const CAN_Device_t* device, const uint8_t* data, uint8_t len);
    /** @brief 查询编译期配置；无效总线返回 CAN_INVALID_INDEX/0。 */
    uint8_t CAN_GetBusProfile(CanType_e bus);
    uint8_t CAN_GetBusPayloadCapacity(CanType_e bus);

    /** @brief 累积诊断计数及峰值；Init/Task 通过快照读取，单位见字段名。
     * @details 硬件 lost 为事件次数，无法推算实际丢失帧数；所有计数允许回绕。
     */
    typedef struct
    {
        uint32_t rx_dropped;
        uint32_t rx_rejected;
        uint32_t rx_hal_errors;
        uint32_t rx_hw_lost;
        uint32_t tx_busy;
        uint32_t tx_rejected;
        uint32_t tx_hal_errors;
        uint32_t recovery_failed;
        uint32_t last_error_code;
        uint32_t rx_queue_high_water;
        uint32_t max_rx_age_ms;
    } CAN_BusStats_t;
    typedef struct
    {
        uint32_t max_service_us;
        uint32_t max_task_us;
    } CAN_ServiceStats_t;
    uint8_t CAN_GetBusStats(CanType_e bus, CAN_BusStats_t* stats);
    void CAN_GetServiceStats(CAN_ServiceStats_t* stats);
    /** @brief 由 CANTask 单一调用者记录整轮耗时（含电机服务）。 */
    void CAN_RecordTaskDuration(uint32_t duration_us);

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
     * 这个函数仅允许 Init/Task 上下文调用，禁止在 ISR 或临界区内调用。
     */
    uint8_t CAN_SendFrame(CanType_e bus, uint32_t id, uint8_t is_ext, const uint8_t* data, uint8_t len);

    /**
     * @brief 使用设备总线配置发送经典或 FD 数据；保留原有锁等待行为。
     *
     * @param device 指向一个设备描述结构体。
     * @param data 指向发送数据区。
     * @param len 经典/达妙最多 8 字节；FD BoardLink 支持配置容量内的合法 DLC 长度。
     *
     * @retval 1 成功写入硬件 FIFO（不表示已发送或 ACK）。
     * @retval 0 发送失败。
     */
    uint8_t CAN_SendDevice(const CAN_Device_t* device, const uint8_t* data, uint8_t len);

    /**
     * @brief 在任务上下文中执行一次 CAN 服务处理。
     *
     * @param wait_ms
     * 等待接收队列数据的最长阻塞时间，单位 ms。
     * 传 0 表示不等待队列，但仍处理本轮已有数据及维护逻辑。
     * wait_ms 仅作用于短帧队列；混合 FD 使用推荐值 0，避免长帧被额外延迟。
     *
     * @details
     * 这个函数适合放在你自己的 RTOS 任务循环里调用。
     * 单次调用会完成：
     * - 有界分发短帧队列与独立的 FD BoardLink 队列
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

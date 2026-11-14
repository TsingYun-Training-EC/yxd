#ifndef UART_MANAGER_H
#define UART_MANAGER_H

#include "stm32h7xx_hal.h"

constexpr size_t UART_MAX_COUNT = 10;

using RxCpltCallback = void(void* context);
using RxEventCallback = void(void* context, uint16_t size);
using RxAbortCallback = void(void* context);
using RxErrorCallback = void(void* context, uint32_t error_code);
using TxCpltCallback = void(void* context);
using TxErrorCallback = void(void* context, uint32_t error_code);

/**
 * @brief UART Rx设备
 */
struct UartRxDevice
{
    uint32_t uart_id = 0;                 // UART端口编号 (UARTx/USARTx)
    UART_HandleTypeDef* huart = nullptr;  // UART句柄 (注册后由UartManager负责填写)

    void* context = nullptr;                       // 上下文指针
    RxCpltCallback* rx_cplt_callback = nullptr;    // Rx接收完毕回调函数
    RxEventCallback* rx_event_callback = nullptr;  // Rx事件回调函数 (空闲中断)
    RxAbortCallback* rx_abort_callback = nullptr;  // Rx中止接收回调函数
    RxErrorCallback* rx_error_callback = nullptr;  // Rx错误回调函数

    bool StartReceive(uint8_t* buffer, size_t length);          // 开启接收
    bool StartIdleReceive(uint8_t* buffer, size_t max_length);  // 开启空闲中断接收
    bool AbortReceive();                                        // 停止接收
    bool IsRxBusy();                                            // 判断是否正在接收
};

/**
 * @brief UART Tx设备
 */
struct UartTxDevice
{
    uint32_t uart_id = 0;                 // UART端口编号 (UARTx/USARTx)
    UART_HandleTypeDef* huart = nullptr;  // UART句柄 (注册后由UartManager负责填写)

    void* context = nullptr;                       // 上下文指针
    TxCpltCallback* tx_cplt_callback = nullptr;    // Tx发送完毕回调函数
    TxErrorCallback* tx_error_callback = nullptr;  // Tx错误回调函数

    bool StartTransmit(const uint8_t* buffer, size_t length);  // 发送数据
    bool IsTxBusy();                                           // 判断是否正在发送
};

struct UartRoute
{
    UART_HandleTypeDef* huart = nullptr;

    UartRxDevice* rx_device = nullptr;
    UartTxDevice* tx_device = nullptr;
};

/**
 * @brief UART管理器
 * @details 负责UART设备的注册，设备冲突检查，中断回调转发；不负责具体的UART收发逻辑
 */
class UartManager
{
private:
    UartRoute routes[UART_MAX_COUNT]{};
    size_t route_n = 0;

public:
    /**
     * @brief 注册Rx设备
     * @param rx_device Rx设备对象
     */
    void RegisterRx(UartRxDevice* rx_device);

    /**
     * @brief 注册Tx设备
     * @param tx_device Tx设备对象
     */
    void RegisterTx(UartTxDevice* tx_device);

    void UartRxCpltCallback(UART_HandleTypeDef* huart);

    void UartRxEventCallback(UART_HandleTypeDef* huart, uint16_t size);

    void UartRxAbortCallback(UART_HandleTypeDef* huart);

    void UartTxCpltCallback(UART_HandleTypeDef* huart);

    void UartErrorCallback(UART_HandleTypeDef* huart, uint32_t error_code);

private:
    UartRoute* GetRoute(UART_HandleTypeDef* huart, bool create_if_nonexist);

public:
    static UART_HandleTypeDef* GetHandleByID(uint32_t id);  // 根据端口编号返回UART句柄

    static UartManager manager;
};

#endif  // UART_MANAGER_H

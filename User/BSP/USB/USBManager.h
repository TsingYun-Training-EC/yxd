#ifndef USB_MANAGER_H
#define USB_MANAGER_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief USB CDC接收回调转发入口
 * @details 供CubeMX生成的usbd_cdc_if.c调用，不在这里解析业务协议。
 */
void USBManager_RxCallback(uint8_t* buffer, uint32_t length);

/**
 * @brief USB CDC发送完成回调转发入口
 * @details 供CubeMX生成的usbd_cdc_if.c调用。
 */
void USBManager_TxCpltCallback(void);

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

using UsbRxCallback = void(void* context, const uint8_t* data, uint16_t size);
using UsbTxCpltCallback = void(void* context);

/**
 * @brief USB CDC Rx设备
 */
struct UsbRxDevice
{
    void* context = nullptr;                  // 上下文指针
    UsbRxCallback* rx_callback = nullptr;     // Rx接收回调函数
};

/**
 * @brief USB CDC Tx设备
 */
struct UsbTxDevice
{
    void* context = nullptr;                          // 上下文指针
    UsbTxCpltCallback* tx_cplt_callback = nullptr;    // Tx发送完成回调函数

    bool StartTransmit(const uint8_t* buffer, size_t length);  // 发送数据
    bool IsTxBusy();                                           // 判断是否正在发送
};

/**
 * @brief USB CDC管理器
 * @details 负责USB CDC设备注册、冲突检查、底层发送和回调转发；不负责具体协议解析。
 */
class USBManager
{
private:
    UsbRxDevice* rx_device = nullptr;
    UsbTxDevice* tx_device = nullptr;

public:
    /**
     * @brief 注册Rx设备
     * @param rx_device Rx设备对象
     */
    void RegisterRx(UsbRxDevice* rx_device);

    /**
     * @brief 注册Tx设备
     * @param tx_device Tx设备对象
     */
    void RegisterTx(UsbTxDevice* tx_device);

    void UsbRxCallback(uint8_t* buffer, uint32_t length);

    void UsbTxCpltCallback();

    static USBManager manager;
};

#endif  // __cplusplus

#endif  // USB_MANAGER_H

#include "USBManager.h"

#include <cassert>

#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "usb_device.h"

extern "C"
{
    extern USBD_HandleTypeDef hUsbDeviceHS;
}

bool UsbTxDevice::StartTransmit(const uint8_t* buffer, size_t length)
{
    assert(buffer != nullptr);

    if (length == 0)
        return false;

    if (length > UINT16_MAX)
        return false;

    if (IsTxBusy())
        return false;

    auto status = CDC_Transmit_HS((uint8_t*)buffer, (uint16_t)length);
    return status == USBD_OK;
}

bool UsbTxDevice::IsTxBusy()
{
    auto* hcdc = (USBD_CDC_HandleTypeDef*)hUsbDeviceHS.pClassData;
    if (hcdc == nullptr)
        return true;

    return hcdc->TxState != 0;
}

void USBManager::RegisterRx(UsbRxDevice* rx_device)
{
    assert(rx_device != nullptr);
    assert(this->rx_device == nullptr);

    this->rx_device = rx_device;
}

void USBManager::RegisterTx(UsbTxDevice* tx_device)
{
    assert(tx_device != nullptr);
    assert(this->tx_device == nullptr);

    this->tx_device = tx_device;
}

void USBManager::UsbRxCallback(uint8_t* buffer, uint32_t length)
{
    if (buffer == nullptr)
        return;

    if (length > UINT16_MAX)
        length = UINT16_MAX;

    if (rx_device != nullptr && rx_device->rx_callback != nullptr)
    {
        (*rx_device->rx_callback)(rx_device->context, buffer, (uint16_t)length);
    }
}

void USBManager::UsbTxCpltCallback()
{
    if (tx_device != nullptr && tx_device->tx_cplt_callback != nullptr)
    {
        (*tx_device->tx_cplt_callback)(tx_device->context);
    }
}

USBManager USBManager::manager{};

extern "C" void USBManager_RxCallback(uint8_t* buffer, uint32_t length)
{
    USBManager::manager.UsbRxCallback(buffer, length);
}

extern "C" void USBManager_TxCpltCallback(void)
{
    USBManager::manager.UsbTxCpltCallback();
}

#ifndef VISION_TASK_H
#define VISION_TASK_H

#include "VisionProtocol.h"
#include "VisionData.h"
#include "Task_Para.h"
#include "UsbReceiver.h"
#include "UsbSender.h"

/**
 * @brief 视觉通信任务
 */
class VisionTask
{
public:
    VisionReceiver<VisionRecvData> receiver{};

    const VisionRecvData& recv_data = receiver.data;
    VisionSendData send_data{};

    uint8_t send_buffer[sizeof(VisionSendData) + 5];

    UsbReceiver usb_receiver{};
    UsbSender usb_sender{};

public:
    void Init();
    void Service(uint32_t now_ms);
    bool HealthCheck();
    static TaskPara GetTaskPara();

    bool Online();

private:
    void TxData_Collect();
    void RxData_Dispatch();
};

#endif  // VISION_TASK_H

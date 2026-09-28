#include "VisionTask.h"
#include "elog.h"

void VisionTask::TxData_Collect()
{
}

void VisionTask::RxData_Dispatch()
{
}

void VisionTask::Init()
{
    receiver.Init();

    usb_receiver.Init(sizeof(VisionRecvData) + 5);
    usb_sender.Init(sizeof(VisionSendData) + 5, 0);
}

void VisionTask::Service(uint32_t now_ms)
{
    usb_receiver.Handle();
    if (size_t rx_length = usb_receiver.Available())
    {
        receiver.DataReceived(usb_receiver.Data(), rx_length);
        usb_receiver.ConsumeData();
    }
    receiver.Service(now_ms);
    if (receiver.Online())
        RxData_Dispatch();

    TxData_Collect();
    size_t send_size = VisionFrameConstruct(&send_data, sizeof(VisionSendData), send_buffer);
    usb_sender.WriteData(send_buffer, send_size);
    usb_sender.Handle();
}

bool VisionTask::HealthCheck()
{
    if (!receiver.Online())
        elog_warn("Vision", "Vision Rx offline");

    return receiver.Online();
}

TaskPara VisionTask::GetTaskPara()
{
    return {
        .period_ms = 1,
        .stack_words = 2048,
        .priority = kPriorityService,
        .timeout = 500,
    };
}

bool VisionTask::Online()
{
    return receiver.Online();
}

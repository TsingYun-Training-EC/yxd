#ifndef IMU_DM_H
#define IMU_DM_H

#include "IMU_Data.h"
#include "Messaging.h"
#include "UartReceiver.h"
#include "UartSender.h"
#include "Task_Para.h"
#include "Buffer.h"

/**
 * @brief 达妙外置IMU驱动参数
 */
struct IMU_DM_Para
{
    uint32_t uart_id = 0;      // UART端口编号
    uint32_t device_addr = 0;  // 从机地址 (对应配置界面的CAN ID)

    bool use_acc_frame = true;            // 是否接收加速度帧
    bool use_angular_speed_frame = true;  // 是否接收角速度帧
    bool use_euler_angle_frame = true;    // 是否接收欧拉角帧
    bool use_quat_frame = true;           // 是否接收四元数帧
};

struct __packed IMU_DM_Frame
{
    uint8_t frame_header = 0xA5;
    uint8_t data_type = 0x0D;
    uint8_t device_addr;
    uint8_t rid;
    uint8_t op = 0;
    float payload[4] = {0, 0, 0, 0};
    uint8_t status = 0;
    uint8_t reserved = 0;
    uint8_t frame_tail = 0x5A;
};

/**
 * @brief 达妙外置IMU驱动
 * @details 采用RS485通讯方式
 */
class IMU_DM
{
public:
    IMU_DM_Para para{};  // 参数

    Output<IMU_Data_t> imu_data_out{};  // IMU数据输出

    IMU_Data_t data;  // IMU数据

private:
    UartReceiver rx_receiver{};
    Buffer rx_buffer{};

    UartSender tx_sender{};
    uint8_t tx_data[sizeof(IMU_DM_Frame) * 4]{};
    size_t tx_data_length = 0;

    uint32_t last_received_time[4] = {UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX};

    uint8_t next_send_rid = 0;

public:
    void Init(const IMU_DM_Para& para);

    void Service(uint32_t now_ms);

    bool HealthCheck();

    static TaskPara GetTaskPara();

    bool Online() const;

private:
    void Service_ProcessBuffer();

    int ProcessFrame(const uint8_t* frame_data, size_t max_size);

    void SendRequestFrame(uint8_t rid);

    static Quaternion DM_EulerZYX_ToQuaternion(float roll, float pitch, float yaw);
};

#endif  // IMU_DM_H

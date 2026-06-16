#ifndef IMU_CH_H
#define IMU_CH_H

#include "IMU_Data.h"
#include "Messaging.h"
#include "UartReceiver.h"
#include "Task_Para.h"

/**
 * @brief IMU HI91数据帧定义
 */
struct __packed IMU_HI91_t
{
    uint8_t frame_header_1;   // 0x5A
    uint8_t frame_header_2;   // 0xA5
    uint16_t payload_length;  // 76
    uint16_t CRC16;

    uint8_t tag;  // 0x91

    uint16_t main_status;
    int8_t temperature;    // 温度 (°C)
    float air_pressure;    // 气压 (Pa)
    uint32_t system_time;  // 时间戳 (ms)
    float acc_b_X;         // 加速度X (G)
    float acc_b_Y;         // 加速度Y (G)
    float acc_b_Z;         // 加速度Z (G)
    float gyr_b_X;         // 角速度X (deg/s)
    float gyr_b_Y;         // 角速度Y (deg/s)
    float gyr_b_Z;         // 角速度Z (deg/s)
    float mag_b_X;         // 磁强度X (μT)
    float mag_b_Y;         // 磁强度Y (μT)
    float mag_b_Z;         // 磁强度Z (μT)
    float roll;            // 横滚角 (deg)
    float pitch;           // 俯仰角 (deg)
    float yaw;             // 航向角 (deg)
    float quat_W;          // 四元数W
    float quat_X;          // 四元数X
    float quat_Y;          // 四元数Y
    float quat_Z;          // 四元数Z
};

static_assert(sizeof(IMU_HI91_t) == 82, "");

/**
 * @brief 超核电子IMU驱动
 */
class IMU_CH
{
public:
    uint32_t uart_id = 0;                         // UART端口编号
    IMU_TransformFunc* transform_func = nullptr;  // 坐标系变换函数

    Output<IMU_Data_t> imu_data_out{};  // IMU数据输出

    IMU_Data_t data;  // IMU数据

private:
    UartReceiver receiver{};  // UART接收对象

    IMU_HI91_t raw_data{};            // IMU原始数据
    uint32_t last_received_time = 0;  // 上次成功接收时间

public:
    void Init();

    void Service(uint32_t now_ms);

    bool HealthCheck();

    static TaskPara GetTaskPara();

private:
    /**
     * @brief 校验IMU数据帧格式
     * @param data 数据帧
     * @param length 长度
     * @return 是否通过校验
     */
    static bool Validate(const uint8_t* data, size_t length);

    /**
     * @brief CRC16计算函数 (IMU厂商提供)
     */
    static void IMU_CRC16_Update(uint16_t* currentCrc, const uint8_t* src, uint32_t lengthInBytes);
};

#endif  // IMU_CH_H

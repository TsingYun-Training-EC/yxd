#ifndef IMU_TASK_H
#define IMU_TASK_H

#include "main.h"
#include "usart.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

void IMU_CRC16_Update(uint16_t *current_crc, const uint8_t *src, uint32_t length_in_bytes);

#ifdef __cplusplus
}
#endif

/**
 * @brief HI91 原始数据帧
 * @note 按照模块输出协议定义，整帧固定长度 82 字节
 */
#pragma pack(push, 1)
typedef struct
{
    uint8_t frame_header_1;   // 0x5A
    uint8_t frame_header_2;   // 0xA5
    uint16_t payload_length;  // 76
    uint16_t crc16;

    uint8_t tag;              // 0x91
    uint16_t main_status;
    int8_t temperature;
    float air_pressure;
    uint32_t system_time;

    float acc_b_X;
    float acc_b_Y;
    float acc_b_Z;

    float gyr_b_X;
    float gyr_b_Y;
    float gyr_b_Z;

    float mag_b_X;
    float mag_b_Y;
    float mag_b_Z;

    float roll;
    float pitch;
    float yaw;

    float quat_W;
    float quat_X;
    float quat_Y;
    float quat_Z;
} IMU_HI91_t;
#pragma pack(pop)

#define IMU_RX_LEN 82U

/**
 * @brief 上层常用的 IMU 处理后数据
 */
typedef struct
{
    float ax;
    float ay;
    float az;

    float wx;
    float wy;
    float wz;

    float rol;
    float pit;
    float yaw;

    float negative_wx;
    float negative_wy;
    float negative_wz;

    float negative_rol;
    float negative_pit;
    float negative_yaw;
} imu_t;

typedef enum
{
    IMU_DATA_WX,
    IMU_DATA_WY,
    IMU_DATA_WZ,
    IMU_DATA_ROL,
    IMU_DATA_PIT,
    IMU_DATA_YAW,
    IMU_DATA_NEGATIVE_WX,
    IMU_DATA_NEGATIVE_WY,
    IMU_DATA_NEGATIVE_WZ,
    IMU_DATA_NEGATIVE_ROL,
    IMU_DATA_NEGATIVE_PIT,
    IMU_DATA_NEGATIVE_YAW
} ImuDataName_e;

/**
 * @brief IMU 组件
 *
 * @details
 * - 在 UART 回调里只做拷贝和置标志
 * - 在 RTOS 任务里调用 Service() 完成解析和看门狗处理
 */
class IMU
{
public:
    IMU();

    /**
     * @brief 初始化 IMU 组件
     * @param uart 绑定的 UART 句柄
     */
    void Init(UART_HandleTypeDef *uart);

    /**
     * @brief 启动一次 DMA 接收
     * @note 一般在 Init() 后调用一次即可
     */
    void StartReceive();

    /**
     * @brief 重置 IMU 接收状态并重新拉起 DMA
     */
    void Reset();

    /**
     * @brief UART DMA 接收完成回调
     * @note 应在 HAL_UART_RxCpltCallback 中转调进来
     */
    void UartRxCpltCallback();

    /**
     * @brief IMU 服务函数
     * @param now_ms 当前系统时间戳，通常传 HAL_GetTick()
     *
     * @details
     * 建议在你自己的 RTOS 任务循环里周期调用。
     * 它会：
     * - 处理一帧新收到的数据
     * - 更新 online 状态
     * - 检查是否超时并必要时自动 Reset()
     */
    void Service(uint32_t now_ms);

    /**
     * @brief IMU 是否在线
     */
    bool Online() const;

    /**
     * @brief 获取处理后的数据结构
     */
    const imu_t &GetData() const;

    /**
     * @brief 获取某个数据成员指针
     */
    const float *GetpData(ImuDataName_e data_name) const;

private:
    bool ProcessFrame(const uint8_t *data);
    void ProcessData();
    void RestartReceive();

private:
    UART_HandleTypeDef *uart_handle;

    uint8_t rx_data[IMU_RX_LEN];
    uint8_t rx_data_copy[IMU_RX_LEN];

    volatile bool rx_available;
    uint32_t last_rx_tick;
    uint32_t last_reset_tick;
    bool online_flag;

public:
    IMU_HI91_t Data;
    imu_t ProcessedData;

    static IMU imu;
};

#endif // IMU_TASK_H

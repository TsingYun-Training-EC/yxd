#ifndef __JUDGETASK_H
#define __JUDGETASK_H

#include "main.h"
#include "usart.h"
#include "freertos.h"
#include "task.h"
#include "semphr.h"
#include <stdint.h>
#include <stddef.h>

/* ========================= 基础工具宏 ========================= */

#define MAKE_UINT16(LOW_BYTE, HIGH_BYTE) \
    ((((uint16_t)(HIGH_BYTE)) << 8) | (uint16_t)(LOW_BYTE))

#define LOW_BYTE(VALUE) \
    ((uint8_t)(VALUE))

#define HIGH_BYTE(VALUE) \
    ((uint8_t)((VALUE) >> 8))

/* ========================= 数据所属链路 ========================= */

typedef enum
{
    JUDGE_NORMAL_ROUTE = 0,
    JUDGE_TRANSMISSION_ROUTE
} JudgeRoute_e;

/********* 常规链路 - 机器人接收的数据类型 *********/

#pragma pack(push, 1)

/**
 * @brief 比赛状态数据
 * 地址: 0x0001
 */
typedef struct
{
    uint8_t game_type : 4;
    uint8_t game_progress : 4;
    uint16_t stage_remain_time;
    uint64_t SyncTimeStamp;
} ext_game_status_t;

/**
 * @brief 比赛结果数据
 * 地址: 0x0002
 */
typedef struct
{
    uint8_t winner;
} ext_game_result_t;

/**
 * @brief 机器人血量数据
 * 地址: 0x0003
 */
typedef struct
{
    uint16_t ally_1_robot_HP;
    uint16_t ally_2_robot_HP;
    uint16_t ally_3_robot_HP;
    uint16_t ally_4_robot_HP;
    uint16_t reserved;
    uint16_t ally_7_robot_HP;
    uint16_t ally_outpost_HP;
    uint16_t ally_base_HP;
} ext_game_robot_HP_t;

/**
 * @brief 场地事件数据
 * 地址: 0x0101
 */
typedef struct
{
    uint32_t event_data;
} ext_event_data_t;

/**
 * @brief 裁判警告信息
 * 地址: 0x0104
 */
typedef struct
{
    uint8_t level;
    uint8_t offending_robot_id;
    uint8_t count;
} ext_referee_warning_t;

/**
 * @brief 飞镖发射数据
 * 地址: 0x0105
 */
typedef struct
{
    uint8_t dart_remaining_time;
    uint16_t dart_info;
} ext_dart_data_t;

/**
 * @brief 机器人状态数据
 * 地址: 0x0201
 */
typedef struct
{
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t current_HP;
    uint16_t maximum_HP;
    uint16_t shooter_barrel_cooling_value;
    uint16_t shooter_barrel_heat_limit;
    uint16_t chassis_power_limit;
    uint8_t power_management_gimbal_output : 1;
    uint8_t power_management_chassis_output : 1;
    uint8_t power_management_shooter_output : 1;
} ext_game_robot_status_t;

/**
 * @brief 功率热量数据
 * 地址: 0x0202
 */
typedef struct
{
    uint16_t reserved;
    uint16_t reserved_2;
    float reserved_3;
    uint16_t buffer_energy;
    uint16_t shooter_17mm_1_barrel_heat;
    uint16_t shooter_42mm_barrel_heat;
} ext_power_heat_data_t;

/**
 * @brief 机器人位置
 * 地址: 0x0203
 */
typedef struct
{
    float x;
    float y;
    float angle;
} ext_game_robot_pos_t;

/**
 * @brief 增益 / buff 数据
 * 地址: 0x0204
 */
typedef struct
{
    uint8_t recovery_buff;
    uint16_t cooling_buff;
    uint8_t defence_buff;
    uint8_t vulnerability_buff;
    uint16_t attack_buff;
    uint8_t remaining_energy;
} ext_buff_t;

/**
 * @brief 伤害状态
 * 地址: 0x0206
 */
typedef struct
{
    uint8_t armor_id : 4;
    uint8_t hurt_type : 4;
} ext_robot_hurt_t;

/**
 * @brief 实时射击信息
 * 地址: 0x0207
 */
typedef struct
{
    uint8_t bullet_type;
    uint8_t shooter_number;
    uint8_t launching_frequency;
    float initial_speed;
} ext_shoot_data_t;

/**
 * @brief 子弹剩余发射数
 * 地址: 0x0208
 */
typedef struct
{
    uint16_t projectile_allowance_17mm;
    uint16_t projectile_allowance_42mm;
    uint16_t remaining_gold_coin;
    uint16_t projectile_allowance_fortress;
} ext_bullet_remaining_t;

/**
 * @brief RFID 状态
 * 地址: 0x0209
 */
typedef struct
{
    uint32_t rfid_status;
    uint8_t rfid_status_2;
} ext_rfid_status_t;

/**
 * @brief 飞镖客户端指令
 * 地址: 0x020A
 */
typedef struct
{
    uint8_t dart_launch_opening_status;
    uint8_t reserve;
    uint16_t target_change_time;
    uint16_t latest_launch_cmd_time;
} ext_dart_client_cmd_t;

/**
 * @brief 地面机器人位置数据
 * 地址: 0x020B
 */
typedef struct
{
    float hero_x;
    float hero_y;
    float engineer_x;
    float engineer_y;
    float standard_3_x;
    float standard_3_y;
    float standard_4_x;
    float standard_4_y;
    float reserved;
    float reserved2;
} ext_ground_robot_pos_t;

/**
 * @brief 雷达标记进度
 * 地址: 0x020C
 */
typedef struct
{
    uint16_t mark_progress;
} ext_radar_mark_data_t;

/**
 * @brief 哨兵信息
 * 地址: 0x020D
 */
typedef struct
{
    uint32_t sentry_info;
    uint16_t sentry_info_2;
} ext_sentry_info_t;

/**
 * @brief 雷达信息
 * 地址: 0x020E
 */
typedef struct
{
    uint8_t radar_info;
} ext_radar_info_t;

/**
 * @brief 小地图交互数据
 * 地址: 0x0303
 */
typedef struct
{
    float target_position_x;
    float target_position_y;
    uint8_t cmd_keyboard;
    uint8_t target_robot_id;
    uint16_t cmd_source;
} ext_map_command_t;

/********* 图传链路 - 机器人接收的数据类型 *********/

/**
 * @brief 自定义控制器与机器人交互数据
 * 地址: 0x0302
 */
typedef struct
{
    uint8_t data[30];
    uint8_t data_size;
} ext_custom_robot_data_t;

/**
 * @brief 键鼠遥控数据
 * 地址: 0x0304
 */
typedef struct
{
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    int8_t left_button_down;
    int8_t right_button_down;
    uint16_t keyboard_value;
    uint16_t reserved;
} ext_remote_control_t;

/**
 * @brief 图传链路遥控器原始数据
 */
typedef struct
{
    uint16_t channel_0;
    uint16_t channel_1;
    uint16_t channel_2;
    uint16_t channel_3;

    uint8_t mode_switch;
    uint8_t pause;
    uint8_t fn_1;
    uint8_t fn_2;
    uint16_t wheel;
    uint8_t trigger;

    uint8_t mouse_left;
    uint8_t mouse_right;
    uint8_t mouse_middle;
} ext_transmission_remote_data_t;

/**
 * @brief 设置图传信道结果
 * 地址: 0x0F01
 */
typedef struct
{
    uint8_t status_code;
} ext_set_transmission_channel_result_t;

/**
 * @brief 获取图传信道结果
 * 地址: 0x0F02
 */
typedef struct
{
    uint8_t channel;
} ext_get_transmission_channel_result_t;

/********* 常规链路 - 机器人发送的数据类型 *********/

typedef struct
{
    uint8_t intention;
    uint16_t start_position_x;
    uint16_t start_position_y;
    int8_t delta_x[49];
    int8_t delta_y[49];
    uint16_t sender_id;

    const JudgeRoute_e ROUTE = JUDGE_NORMAL_ROUTE;
    const uint16_t CMD_ID = 0x0307;
} ext_map_data_t;

typedef struct
{
    uint16_t sender_id;
    uint16_t receiver_id;
    uint8_t user_data[30];

    const JudgeRoute_e ROUTE = JUDGE_NORMAL_ROUTE;
    const uint16_t CMD_ID = 0x0308;
} ext_custom_info_t;

/********* 图传链路 - 机器人发送的数据类型 *********/

typedef struct
{
    uint8_t data[30];

    const JudgeRoute_e ROUTE = JUDGE_TRANSMISSION_ROUTE;
    const uint16_t CMD_ID = 0x0309;
} ext_robot_custom_data_t;

typedef struct
{
    uint8_t data[150];

    const JudgeRoute_e ROUTE = JUDGE_TRANSMISSION_ROUTE;
    const uint16_t CMD_ID = 0x0310;
} ext_robot_custom_data_2_t;

typedef struct
{
    uint8_t channel;

    const JudgeRoute_e ROUTE = JUDGE_TRANSMISSION_ROUTE;
    const uint16_t CMD_ID = 0x0F01;
} ext_get_transmission_channel_t;

typedef struct
{
    const JudgeRoute_e ROUTE = JUDGE_TRANSMISSION_ROUTE;
    const uint16_t CMD_ID = 0x0F02;
} ext_set_transmission_channel_t;

/********* 数据帧格式定义 *********/

/**
 * @brief 裁判系统帧头
 */
typedef struct
{
    uint8_t SOF;
    uint16_t data_length;
    uint8_t seq;
} JudgeFrameHeader_t;

#pragma pack(pop)

/* ========================= 协议常量 ========================= */

constexpr uint8_t JUDGE_FRAME_SOF = 0xA5;

constexpr uint8_t TRANSMISSION_REMOTE_SOF_1 = 0xA9;
constexpr uint8_t TRANSMISSION_REMOTE_SOF_2 = 0x53;
constexpr size_t TRANSMISSION_REMOTE_FRAME_LEN = 21;
constexpr uint16_t TRANSMISSION_REMOTE_CMD_ID = 0xF304;

/* ========================= 接收/发送缓冲参数 ========================= */

size_t UART_Get_ReceivedLength(UART_HandleTypeDef *huart);

const size_t JUDGE_RX_RECV_LEN = 128;
const size_t JUDGE_RX_BUFFER_LEN = 1024;

typedef void(*JudgeFrameReceivedCallback_t)(uint16_t command_id,
                                            const uint8_t *data,
                                            size_t size);



constexpr size_t JUDGE_TX_BUFFER_LEN = 1024;
constexpr size_t JUDGE_TX_SEND_LIMIT = 256;

/* ========================= 数据接收回调 ========================= */

typedef void(*JudgeReceiveCallback_t)(const uint8_t *data, size_t size);

/* ========================= JudgeData_t ========================= */

typedef struct
{
    ext_game_status_t GameStatus;
    ext_game_result_t GameResult;
    ext_game_robot_HP_t RobotHP;
    ext_event_data_t EventData;
    ext_referee_warning_t RefereeWarning;
    ext_dart_data_t DartData;
    ext_game_robot_status_t RobotStatus;
    ext_power_heat_data_t PowerHeat;
    ext_game_robot_pos_t RobotPos;
    ext_buff_t Buff;
    ext_robot_hurt_t RobotHurt;
    ext_shoot_data_t ShootData;
    ext_bullet_remaining_t BulletRemaining;
    ext_rfid_status_t RfidStatus;
    ext_dart_client_cmd_t DartClientCmd;
    ext_ground_robot_pos_t GroundRobotPos;
    ext_radar_mark_data_t RadarMarkData;
    ext_sentry_info_t SentryInfo;
    ext_radar_info_t RadarInfo;
    ext_custom_robot_data_t CustomRobotData;
    ext_map_command_t MapCommand;
    ext_remote_control_t RemoteControl;
    ext_transmission_remote_data_t TransmissionRemoteData;
    ext_set_transmission_channel_result_t SetTransmissionChannel_Result;
    ext_get_transmission_channel_result_t GetTransmissionChannel_Result;
} JudgeData_t;

/* ========================= 路由信息表 ========================= */

class JudgeDataTypeInfo
{
public:
    uint16_t command_id;
    void *copy_target = nullptr;
    size_t copy_expected_size;
    JudgeReceiveCallback_t callback = nullptr;

    JudgeDataTypeInfo(uint16_t command_id_,
                      void *copy_target_,
                      size_t copy_expected_size_,
                      JudgeReceiveCallback_t callback_);

    static JudgeDataTypeInfo LIST_END;
};

JudgeDataTypeInfo *Get_Judge_Normal_DataTypes();
JudgeDataTypeInfo *Get_Judge_Transmission_DataTypes();

/* ========================= UART接收器 ========================= */

class JudgeUartReceiver
{
private:
    uint8_t rx_data[JUDGE_RX_RECV_LEN];
    uint8_t buffer[JUDGE_RX_BUFFER_LEN];
    size_t buffer_count;

    void Process_Buffer();
    size_t Process_Frame(const uint8_t *content, size_t available_size);
    size_t Process_TransmissionRemoteFrame(const uint8_t *content, size_t available_size);

public:
    UART_HandleTypeDef *HUart;
    JudgeFrameReceivedCallback_t FrameReceivedCallback;
    bool Online;
    bool EnableTransmissionRemoteProtocol = false;

    uint32_t last_rx_tick;
    uint32_t last_reset_tick;

    void Init(UART_HandleTypeDef *huart,
              JudgeFrameReceivedCallback_t callback,
              bool enable_transmission_remote_protocol = false);

    void StartReceive();
    void Reset();
    void Service(uint32_t now_ms);

    void Handle(); // 老接口兼容
    void UartRxCpltCallback();
};

/* ========================= UART发送器 ========================= */

bool UART_TransmitReady(UART_HandleTypeDef *huart);

class JudgeUartSender
{
private:
    uint8_t tx_data[JUDGE_TX_SEND_LIMIT];
    uint8_t buffer[JUDGE_TX_BUFFER_LEN];
    size_t buffer_count;

    size_t ConstructFrame(uint8_t *buf,
                          size_t available_length,
                          uint16_t command_id,
                          const uint8_t *data,
                          size_t data_length);

public:
    UART_HandleTypeDef *HUart;

    void Init(UART_HandleTypeDef *huart);
    void Send(uint16_t command_id, const uint8_t *data, size_t data_length);

    void Reset();
    void Service();
    void Handle(); // 老接口兼容
};

/* ========================= Judge主类 ========================= */

class Judge
{
private:
    JudgeUartReceiver normal_receiver;
    JudgeUartReceiver transmission_receiver;

    JudgeUartSender normal_sender;
    JudgeUartSender transmission_sender;

    void Process_Data(uint16_t command_id,
                      const uint8_t *data,
                      size_t size,
                      const JudgeDataTypeInfo *data_type_list);

    void Process_DataWithType(const JudgeDataTypeInfo &info,
                              const uint8_t *data,
                              size_t size);

    static void Normal_FrameReceivedCallback(uint16_t command_id,
                                             const uint8_t *data,
                                             size_t size);

    static void Transmission_FrameReceivedCallback(uint16_t command_id,
                                                   const uint8_t *data,
                                                   size_t size);

public:
    JudgeData_t Data;

    void Init();
    void InitNormal(UART_HandleTypeDef *huart);
    void InitTransmission(UART_HandleTypeDef *huart);

    void Reset();               // 老接口兼容
    void Service(uint32_t now_ms);
    void Handle();              // 老接口兼容

    void NormalUartRxCpltCallback();
    void TransmissionUartRxCpltCallback();

    void Normal_UartRxCpltCallback();        // 老接口兼容
    void Transmission_UartRxCpltCallback();  // 老接口兼容

    bool NormalOnline() const;
    bool TransmissionOnline() const;
    bool Online() const;

    bool Normal_Online() const;
    bool Transmission_Online() const;

    void Normal_Send(uint16_t command_id, const uint8_t *data, size_t data_length);
    void Transmission_Send(uint16_t command_id, const uint8_t *data, size_t data_length);

    template <typename TData>
    void Send(const TData &data_object)
    {
        if (TData::ROUTE == JUDGE_NORMAL_ROUTE)
        {
            Normal_Send(TData::CMD_ID,
                        (const uint8_t *)(&data_object),
                        sizeof(TData));
        }
        else
        {
            Transmission_Send(TData::CMD_ID,
                              (const uint8_t *)(&data_object),
                              sizeof(TData));
        }
    }

    static Judge judge;
};

/* ========================= 键鼠辅助接口 ========================= */

typedef uint16_t Key_t;

namespace Keys
{
    constexpr Key_t W     = 1U << 0;
    constexpr Key_t S     = 1U << 1;
    constexpr Key_t A     = 1U << 2;
    constexpr Key_t D     = 1U << 3;
    constexpr Key_t SHIFT = 1U << 4;
    constexpr Key_t CTRL  = 1U << 5;
    constexpr Key_t Q     = 1U << 6;
    constexpr Key_t E     = 1U << 7;
    constexpr Key_t R     = 1U << 8;
    constexpr Key_t F     = 1U << 9;
    constexpr Key_t G     = 1U << 10;
    constexpr Key_t Z     = 1U << 11;
    constexpr Key_t X     = 1U << 12;
    constexpr Key_t C     = 1U << 13;
    constexpr Key_t V     = 1U << 14;
    constexpr Key_t B     = 1U << 15;
}

int16_t KeyMouse_GetMouseXSpeed();
int16_t KeyMouse_GetMouseYSpeed();
int16_t KeyMouse_GetMouseWheelSpeed();

bool KeyMouse_GetMouseLeft();
bool KeyMouse_GetMouseRight();
bool KeyMouse_GetKey(Key_t key);

#endif /* __JUDGETASK_H */

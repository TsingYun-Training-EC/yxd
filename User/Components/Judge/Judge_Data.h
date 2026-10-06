#ifndef JUDGE_DATA_H
#define JUDGE_DATA_H

#include <cstdint>
#include "Judge_Para.h"
#include "Messaging.h"

#define JUDGE_FRAME_INFO(cmd_id, route, type, freq)      \
    static constexpr uint16_t FRAME_CMD_ID = (cmd_id);     \
    static constexpr JudgeRouteType FRAME_ROUTE = (route); \
    static constexpr JudgeFrameType FRAME_TYPE = (type);   \
    static constexpr float FRAME_FREQ = (freq);

namespace judge
{
    struct __packed GameStatus
    {
        JUDGE_FRAME_INFO(0x0001, JudgeRouteType::Normal, JudgeFrameType::Receive, 1.0f);

        uint8_t game_type : 4;
        uint8_t game_progress : 4;
        uint16_t stage_remain_time;
        uint64_t SyncTimeStamp;
    };

    struct __packed GameResult
    {
        JUDGE_FRAME_INFO(0x0002, JudgeRouteType::Normal, JudgeFrameType::Receive, 0.0f);

        uint8_t winner;
    };

    struct __packed GameRobotHP
    {
        JUDGE_FRAME_INFO(0x0003, JudgeRouteType::Normal, JudgeFrameType::Receive, 3.0f);

        uint16_t ally_1_robot_HP;
        uint16_t ally_2_robot_HP;
        uint16_t ally_3_robot_HP;
        uint16_t ally_4_robot_HP;
        uint16_t reserved;
        uint16_t ally_7_robot_HP;
        uint16_t ally_outpost_HP;
        uint16_t ally_base_HP;
    };

    struct __packed EventData
    {
        JUDGE_FRAME_INFO(0x0101, JudgeRouteType::Normal, JudgeFrameType::Receive, 1.0f);

        uint32_t event_data;
    };

    struct __packed RefereeWarning
    {
        JUDGE_FRAME_INFO(0x0104, JudgeRouteType::Normal, JudgeFrameType::Receive, 1.0f);

        uint8_t level;
        uint8_t offending_robot_id;
        uint8_t count;
    };

    struct __packed DartInfo
    {
        JUDGE_FRAME_INFO(0x0105, JudgeRouteType::Normal, JudgeFrameType::Receive, 1.0f);

        uint8_t dart_remaining_time;
        uint16_t dart_info;
    };

    struct __packed RobotStatus
    {
        JUDGE_FRAME_INFO(0x0201, JudgeRouteType::Normal, JudgeFrameType::Receive, 10.0f);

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
    };

    struct __packed PowerHeatData
    {
        JUDGE_FRAME_INFO(0x0202, JudgeRouteType::Normal, JudgeFrameType::Receive, 10.0f);

        uint16_t reserved;
        uint16_t reserved_2;
        float reserved_3;
        uint16_t buffer_energy;
        uint16_t shooter_17mm_barrel_heat;
        uint16_t shooter_42mm_barrel_heat;
    };

    struct __packed RobotPos
    {
        JUDGE_FRAME_INFO(0x0203, JudgeRouteType::Normal, JudgeFrameType::Receive, 1.0f);

        float x;
        float y;
        float angle;
    };

    struct __packed Buff
    {
        JUDGE_FRAME_INFO(0x0204, JudgeRouteType::Normal, JudgeFrameType::Receive, 3.0f);

        uint8_t recovery_buff;
        uint16_t cooling_buff;
        uint8_t defence_buff;
        uint8_t vulnerability_buff;
        uint16_t attack_buff;
        uint8_t remaining_energy;
    };

    struct __packed HurtData
    {
        JUDGE_FRAME_INFO(0x0206, JudgeRouteType::Normal, JudgeFrameType::Receive, 0.0f);

        uint8_t armor_id : 4;
        uint8_t HP_deduction_reason : 4;
    };

    struct __packed ShootData
    {
        JUDGE_FRAME_INFO(0x0207, JudgeRouteType::Normal, JudgeFrameType::Receive, 0.0f);

        uint8_t bullet_type;
        uint8_t shooter_number;
        uint8_t launching_frequency;
        float initial_speed;
    };

    struct __packed ProjectileAllowance
    {
        JUDGE_FRAME_INFO(0x0208, JudgeRouteType::Normal, JudgeFrameType::Receive, 10.0f);

        uint16_t projectile_allowance_17mm;
        uint16_t projectile_allowance_42mm;
        uint16_t remaining_gold_coin;
        uint16_t projectile_allowance_fortress;
    };

    struct __packed RfidStatus
    {
        JUDGE_FRAME_INFO(0x0209, JudgeRouteType::Normal, JudgeFrameType::Receive, 3.0f);

        uint32_t rfid_status;
        uint8_t rfid_status_2;
    };

    struct __packed DartClientCmd
    {
        JUDGE_FRAME_INFO(0x020A, JudgeRouteType::Normal, JudgeFrameType::Receive, 3.0f);

        uint8_t dart_launch_opening_status;
        uint8_t reserved;
        uint16_t target_change_time;
        uint16_t latest_launch_cmd_time;
    };

    struct __packed GroundRobotPosition
    {
        JUDGE_FRAME_INFO(0x020B, JudgeRouteType::Normal, JudgeFrameType::Receive, 1.0f);

        float hero_x;
        float hero_y;
        float engineer_x;
        float engineer_y;
        float standard_3_x;
        float standard_3_y;
        float standard_4_x;
        float standard_4_y;
        float reserved;
        float reserved_2;
    };

    struct __packed RadarMarkData
    {
        JUDGE_FRAME_INFO(0x020C, JudgeRouteType::Normal, JudgeFrameType::Receive, 1.0f);

        uint16_t mark_progress;
    };

    struct __packed SentryInfo
    {
        JUDGE_FRAME_INFO(0x020D, JudgeRouteType::Normal, JudgeFrameType::Receive, 1.0f);

        uint32_t sentry_info;
        uint16_t sentry_info_2;
    };

    struct __packed RadarInfo
    {
        JUDGE_FRAME_INFO(0x020E, JudgeRouteType::Normal, JudgeFrameType::Receive, 1.0f);

        uint8_t radar_info;
    };

    struct __packed RobotInteraction_Receive
    {
        JUDGE_FRAME_INFO(0x0301, JudgeRouteType::Normal, JudgeFrameType::Receive, 30.0f);

        uint16_t data_cmd_id;
        uint16_t sender_id;
        uint16_t receiver_id;
        uint8_t user_data[112];
    };

    struct __packed RobotInteraction_Send
    {
        JUDGE_FRAME_INFO(0x0301, JudgeRouteType::Normal, JudgeFrameType::Send, 30.0f);

        uint16_t data_cmd_id;
        uint16_t sender_id;
        uint16_t receiver_id;
        uint8_t user_data[112];
    };

    struct __packed CustomRobotData
    {
        JUDGE_FRAME_INFO(0x0302, JudgeRouteType::Transmission, JudgeFrameType::Receive, 30.0f);

        uint16_t data_cmd_id;
        uint16_t sender_id;
        uint16_t receiver_id;
        uint8_t user_data[112];
    };

    struct __packed MapCommand
    {
        JUDGE_FRAME_INFO(0x0303, JudgeRouteType::Transmission, JudgeFrameType::Receive, 0.0f);

        float target_position_x;
        float target_position_y;
        uint8_t cmd_keyboard;
        uint8_t target_robot_id;
        uint16_t cmd_source;
    };

    struct __packed CustomClientData
    {
        JUDGE_FRAME_INFO(0x0306, JudgeRouteType::Transmission, JudgeFrameType::Send, 30.0f);

        uint16_t key_value;
        uint16_t x_position:12;
        uint16_t mouse_left:4;
        uint16_t y_position:12;
        uint16_t mouse_right:4;
        uint16_t reserved;
    };

    struct __packed MapData
    {
        JUDGE_FRAME_INFO(0x0307, JudgeRouteType::Normal, JudgeFrameType::Send, 1.0f);

        uint8_t intention;
        uint16_t start_position_x;
        uint16_t start_position_y;
        int8_t delta_x[49];
        int8_t delta_y[49];
        uint16_t sender_id;
    };

    struct __packed CustomInfo
    {
        JUDGE_FRAME_INFO(0x0308, JudgeRouteType::Normal, JudgeFrameType::Send, 3.0f);

        uint16_t sender_id;
        uint16_t receiver_id;
        uint8_t user_data[30];
    };

    struct __packed RobotCustomData
    {
        JUDGE_FRAME_INFO(0x0309, JudgeRouteType::Transmission, JudgeFrameType::Send, 10.0f);

        uint8_t data[30];
    };

    struct __packed RobotCustomData2
    {
        JUDGE_FRAME_INFO(0x0310, JudgeRouteType::Transmission, JudgeFrameType::Send, 50.0f);

        uint8_t data[300];
    };

    struct __packed RobotCustomData3
    {
        JUDGE_FRAME_INFO(0x0311, JudgeRouteType::Transmission, JudgeFrameType::Receive, 75.0f);

        uint8_t data[30];
    };

    struct TransmissionRemote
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

        int16_t mouse_x;
        int16_t mouse_y;
        int16_t mouse_z;

        uint16_t keyboard_value;
    };

}  // namespace judge

namespace keys
{
    constexpr uint32_t W = 1;
    constexpr uint32_t S = 1 << 1;
    constexpr uint32_t A = 1 << 2;
    constexpr uint32_t D = 1 << 3;
    constexpr uint32_t SHIFT = 1 << 4;
    constexpr uint32_t CTRL = 1 << 5;
    constexpr uint32_t Q = 1 << 6;
    constexpr uint32_t E = 1 << 7;
    constexpr uint32_t R = 1 << 8;
    constexpr uint32_t F = 1 << 9;
    constexpr uint32_t G = 1 << 10;
    constexpr uint32_t Z = 1 << 11;
    constexpr uint32_t X = 1 << 12;
    constexpr uint32_t C = 1 << 13;
    constexpr uint32_t V = 1 << 14;
    constexpr uint32_t B = 1 << 15;
}  // namespace keys

/**
 * @brief 裁判系统发射状态反馈
 */
struct Shoot_JudgeData
{
    float current_heat;  // 当前热量

    float heat_limit;     // 热量上限
    float heat_cooldown;  // 每秒热量冷却

    float bullet_speed;  // 当前弹速

    float shoot_freq_hz;  // 当前射频 (Hz)
};

/**
 * @brief 裁判系统底盘状态反馈
 */
struct Chassis_JudgeData
{
    float power_limit;    // 当前功率上限 (W)
    float buffer_energy;  // 当前剩余缓冲能量 (J)

    std::optional<float> remain_energy_ratio;  // 剩余能量比例 (离散变化，见裁判系统通信协议文档)
};

#endif  // JUDGE_DATA_H

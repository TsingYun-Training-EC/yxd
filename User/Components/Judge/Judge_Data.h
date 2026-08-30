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

#endif  // JUDGE_DATA_H

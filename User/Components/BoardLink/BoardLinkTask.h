#ifndef BOARD_LINK_TASK_H
#define BOARD_LINK_TASK_H

#include "BoardLink.h"

constexpr uint16_t BOARD_LINK_CtoG_BASE_ID = 0x01;
constexpr uint16_t BOARD_LINK_GtoC_BASE_ID = 0x11;

struct GtoC_Data
{
    int x;
};

struct __packed GtoC_PackedData
{
    int x;
};

struct CtoG_Data
{
    int x;
};

struct __packed CtoG_PackedData
{
    int x;
};

class BoardLinkTask
{
    using GtoC_Class = BoardLink<GtoC_Data, GtoC_PackedData>;
    using CtoG_Class = BoardLink<CtoG_Data, CtoG_PackedData>;

private:
#ifdef GIMBAL_BOARD
    CtoG_Class::Receiver receiver;
    GtoC_Class::Transmitter transmitter;
#endif

#ifdef CHASSIS_BOARD
    GtoC_Class::Receiver receiver;
    CtoG_Class::Transmitter transmitter;
#endif

public:
#ifdef GIMBAL_BOARD
    GtoC_Data& GtoC;
    const CtoG_Data& CtoG;
#endif

#ifdef CHASSIS_BOARD
    const GtoC_Data& GtoC;
    CtoG_Data& CtoG;
#endif

public:
    BoardLinkTask();

    void Init();

    void Service(uint32_t now_ms);

    bool HealthCheck();

private:
    static void CtoG_Pack(const CtoG_Data& src, CtoG_PackedData& dst);
    static void CtoG_Unpack(const CtoG_PackedData& src, CtoG_Data& dst);
    static void GtoC_Pack(const GtoC_Data& src, GtoC_PackedData& dst);
    static void GtoC_Unpack(const GtoC_PackedData& src, GtoC_Data& dst);

    void GtoC_Collect();
    void GtoC_Dispatch();
    void CtoG_Collect();
    void CtoG_Dispatch();

public:
    // 在此定义输入/输出消息
#ifdef GIMBAL_BOARD
#endif

#ifdef CHASSIS_BOARD
#endif

public:
    static BoardLinkTask link;
};

#endif /* BOARD_LINK_TASK_H */

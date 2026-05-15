#ifndef BOARD_LINK_TASK_H
#define BOARD_LINK_TASK_H

#include "BoardLink.h"
#include "Messaging.h"

constexpr uint16_t BOARD_LINK_GtoC_BASE_ID = 0x11;  // 云台->底盘 首个CAN帧ID
constexpr uint16_t BOARD_LINK_CtoG_BASE_ID = 0x01;  // 底盘->云台 首个CAN帧ID

#ifdef GIMBAL_BOARD
#define GtoC_Interface Input
#define CtoG_Interface Output
#endif

#ifdef CHASSIS_BOARD
#define GtoC_Interface Output
#define CtoG_Interface Input
#endif

#pragma region Board Link Data Definitions

/**
 * @brief 云台->底盘 数据
 */
struct GtoC_Data
{
    GtoC_Interface<int> x;
};

/**
 * @brief 云台->底盘 打包数据
 */
struct __packed GtoC_PackedData
{
    int x;
};

/**
 * @brief 底盘->云台 数据
 */
struct CtoG_Data
{
    CtoG_Interface<float> y;
};

/**
 * @brief 底盘->云台 打包数据
 */
struct __packed CtoG_PackedData
{
    float y;
};

#pragma endregion

/**
 * @brief 双板通信任务
 */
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
    GtoC_Data& GtoC;  // 云台->底盘 数据
    CtoG_Data& CtoG;  // 底盘->云台 数据

public:
    BoardLinkTask();

    void Init();

    void Service(uint32_t now_ms);

    bool HealthCheck();

private:
#ifdef CHASSIS_BOARD
    static void CtoG_Pack(CtoG_Data& src, CtoG_PackedData& dst);
    static void GtoC_Unpack(const GtoC_PackedData& src, GtoC_Data& dst);
#endif

#ifdef GIMBAL_BOARD
    static void CtoG_Unpack(const CtoG_PackedData& src, CtoG_Data& dst);
    static void GtoC_Pack(GtoC_Data& src, GtoC_PackedData& dst);
#endif

public:
    static BoardLinkTask link;
};

#endif /* BOARD_LINK_TASK_H */

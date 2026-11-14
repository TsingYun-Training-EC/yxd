#ifndef BOARD_LINK_TASK_H
#define BOARD_LINK_TASK_H

#if defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD) || defined(ARM_BOARD)

#include "BoardLink.h"
#include "Task_Para.h"
#include "BoardLink_User.h"

/**
 * @brief 双板通信任务封装
 */
class BoardLinkTask
{
    using GtoC_Class = BoardLink<GtoC_Data, GtoC_PackedData, BOARDLINK_FRAME_BYTES>;
    using CtoG_Class = BoardLink<CtoG_Data, CtoG_PackedData, BOARDLINK_FRAME_BYTES>;

public:
#if defined(GIMBAL_BOARD) || defined(ARM_BOARD)
    CtoG_Class::Receiver receiver;
    GtoC_Class::Transmitter transmitter;
#endif

#ifdef CHASSIS_BOARD
    GtoC_Class::Receiver receiver;
    CtoG_Class::Transmitter transmitter;
#endif

public:
    uint16_t GtoC_id_base = 0x01;     // 云台->底盘 首个CAN帧ID
    uint16_t CtoG_id_base = 0x10;     // 底盘->云台 首个CAN帧ID
    CanType_e can_type = CAN_TYPE_1;  // 使用的CAN总线

    GtoC_Data& GtoC;  // 云台->底盘 数据
    CtoG_Data& CtoG;  // 底盘->云台 数据

public:
    BoardLinkTask();

    void Init();

    void Service(uint32_t now_ms);

    bool HealthCheck();

    static TaskPara GetTaskPara();

private:
#ifdef CHASSIS_BOARD
    static void CtoG_Pack(CtoG_Data& src, CtoG_PackedData& dst);
    static void GtoC_Unpack(const GtoC_PackedData& src, GtoC_Data& dst);
#endif

#if defined(GIMBAL_BOARD) || defined(ARM_BOARD)
    static void CtoG_Unpack(const CtoG_PackedData& src, CtoG_Data& dst);
    static void GtoC_Pack(GtoC_Data& src, GtoC_PackedData& dst);
#endif

public:
    static BoardLinkTask link;
};

#endif  // defined(GIMBAL_BOARD) || defined(CHASSIS_BOARD) || defined(ARM_BOARD)

#endif  // BOARD_LINK_TASK_H

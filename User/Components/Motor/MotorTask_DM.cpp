/**
 * @file MotorTask.DM.cpp
 * @brief 达妙电机协议组件实现文件。
 *
 * @details
 * 本文件实现了达妙电机的几类核心协议能力：
 * - 反馈帧解析
 * - MIT / 位置速度 / 速度 / 力位混控命令打包
 * - 使能 / 失能 / 清错 / 保存零点等特殊命令
 * - 参数读写与参数保存命令
 *
 * 设计原则：
、 * - 组件内部只做协议层事情，不做业务层调度
 * - 不在本地做达妙电机的 PID 计算，目标值由上层给定后直接打包
 */
#include "MotorTask_DM.h"
#include <cmath>
#include "monitor_params.h"

namespace
{
    constexpr float kRadToDeg = 57.2957795f;
    constexpr float kDegToRad = 0.0174532925f;
    constexpr float kDmMaxTemperature = 85.0f;

    void DmCanRxCallback(void* device, const CAN_Frame_t* frame)
    {
        if ((device == nullptr) || (frame == nullptr))
        {
            return;
        }

        uint8_t data[8] = {0};
        const uint8_t len = (frame->dlc > 8U) ? 8U : frame->dlc;
        memcpy(data, frame->data, len);

        Motor_DM* motor = static_cast<Motor_DM*>(device);
        motor->RxFromCAN(data);
    }

    void DmCanOfflineCallback(void* device)
    {
        if (device == nullptr)
        {
            return;
        }

        Motor_DM* motor = static_cast<Motor_DM*>(device);
        motor->SetZeroOutput();
    }
}  // namespace

Motor_DM::Motor_DM()
{
    mode = DM_Motor_MIT;
    MasterID = 0U;
    CAN_ID = 0U;
    CAN_ID_Tx = 0U;

    tx_len = 8U;
    memset(tx_data, 0, sizeof(tx_data));

    targetAngle = 0.0f;
    targetSpeed = 0.0f;
    targetTorque = 0.0f;
    realAngle = 0.0f;
    realSpeed = 0.0f;
    realTorque = 0.0f;

    mit_kp = 0.0f;
    mit_kd = 0.0f;
    mit_torque_ff = 0.0f;

    rx_timeout_cnt = 0U;
    is_safety_stop = 0U;
    enableAngleloop = 0U;
    everRx = 0;

    limits = {};
    status = {};
    feedback = {};
    target = {};

    LoadDefaultLimits();
    UpdateTxIdForMode();
    SyncLegacyFields();
}

void Motor_DM::Init(DM_Motor_Mode _mode, uint16_t _master_id, uint16_t _can_id)
{
    mode = _mode;
    MasterID = _master_id;
    CAN_ID = _can_id;

    tx_len = 8U;
    memset(tx_data, 0, sizeof(tx_data));

    targetAngle = 0.0f;
    targetSpeed = 0.0f;
    targetTorque = 0.0f;
    realAngle = 0.0f;
    realSpeed = 0.0f;
    realTorque = 0.0f;

    mit_kp = 0.0f;
    mit_kd = 0.0f;
    mit_torque_ff = 0.0f;

    rx_timeout_cnt = 0U;
    is_safety_stop = 0U;
    enableAngleloop = 0U;
    everRx = 0;

    limits = {};
    status = {};
    feedback = {};
    target = {};

    LoadDefaultLimits();
    UpdateTxIdForMode();
    SyncLegacyFields();
}

void Motor_DM::SetMode(DM_Motor_Mode _mode)
{
    mode = _mode;

    target.target_angle = 0.0f;
    target.target_speed = 0.0f;
    target.target_torque = 0.0f;
    mit_kp = 0.0f;
    mit_kd = 0.0f;
    mit_torque_ff = 0.0f;

    targetAngle = 0.0f;
    targetSpeed = 0.0f;
    targetTorque = 0.0f;

    UpdateTxIdForMode();
    SetZeroOutput();
}

void Motor_DM::SetMitControl(float kp, float kd, float torque_ff)
{
    mit_kp = kp;
    mit_kd = kd;
    mit_torque_ff = torque_ff;
}

void Motor_DM::SetMitLimits(float p_max, float v_max, float t_max)
{
    if (p_max > 0.0f)
    {
        limits.p_max = p_max;
    }

    if (v_max > 0.0f)
    {
        limits.v_max = v_max;
    }

    if (t_max > 0.0f)
    {
        limits.t_max = t_max;
    }
}

void Motor_DM::EnablePositionLoop(uint8_t enable)
{
    enableAngleloop = (enable != 0U) ? 1U : 0U;
}

void Motor_DM::SetZeroOutput()
{
    target.target_speed = 0.0f;
    target.target_torque = 0.0f;
    target.target_angle = feedback.angle_deg;

    targetAngle = target.target_angle;
    targetSpeed = 0.0f;
    targetTorque = 0.0f;

    memset(tx_data, 0, sizeof(tx_data));
    UpdateTxIdForMode();
}

void Motor_DM::Handle()
{
    CheckProtection();

    if ((is_safety_stop != 0U) || (everRx == 0))
    {
        SetZeroOutput();
        return;
    }

    SyncTargetFromLegacyFields();

    /*
     * Handle() 的职责是：
     * 1. 读取当前 target / mode / MIT 参数
     * 2. 根据当前模式生成协议帧
     * 3. 更新 CAN_ID_Tx 和 tx_len
     *
     * 它不会把数据直接发出去，真正发送由上层通过 CANTask 完成。
     */
    switch (mode)
    {
        case DM_Motor_MIT:
            BuildMitFrame();
            break;

        case DM_Motor_POS:
            BuildPosFrame();
            break;

        case DM_Motor_SPD:
            BuildSpdFrame();
            break;

        case DM_Motor_FPV:
            BuildFpvFrame();
            break;

        default:
            BuildMitFrame();
            break;
    }

    SyncLegacyFields();
}

void Motor_DM::RxFromCAN(uint8_t* data)
{
    if (data == nullptr)
    {
        return;
    }

    everRx = 1;
    rx_timeout_cnt = 0U;
    is_safety_stop = 0U;

    /*
     * 反馈帧格式：
     * D0: ID | ERR<<4
     * D1-D2: POS[15:0]
     * D3-D4: VEL[11:0]
     * D4-D5: T[11:0]
     * D6: T_MOS
     * D7: T_Rotor
     */
    status.state = (data[0] >> 4) & 0x0FU;
    status.error_code = status.state;
    feedback.motor_id = data[0] & 0x0FU;

    const int p_int = (data[1] << 8) | data[2];
    const int v_int = (data[3] << 4) | (data[4] >> 4);
    const int t_int = ((data[4] & 0x0FU) << 8) | data[5];

    const float angle_rad = UintToFloat(p_int, -limits.p_max, limits.p_max, 16);
    const float speed_rad_s = UintToFloat(v_int, -limits.v_max, limits.v_max, 12);
    const float torque_nm = UintToFloat(t_int, -limits.t_max, limits.t_max, 12);

    feedback.angle_deg = angle_rad * kRadToDeg;
    feedback.speed_rad_s = speed_rad_s;
    feedback.torque_nm = torque_nm;

    if (reverseDirection)
    {
        feedback.angle_deg *= -1;
        feedback.speed_rad_s *= -1;
        feedback.torque_nm *= -1;
    }

    status.mos_temp = static_cast<float>(data[6]);
    status.coil_temp = static_cast<float>(data[7]);

    realAngle = feedback.angle_deg;
    realSpeed = feedback.speed_rad_s;
    realTorque = feedback.torque_nm;

    SyncLegacyFields();
}

uint8_t Motor_DM::RegisterCan(CAN_Device_t* can_device, CanType_e bus)
{
    if (can_device == nullptr)
    {
        return CAN_INVALID_INDEX;
    }

    memset(can_device, 0, sizeof(*can_device));
    can_device->bus = bus;
    can_device->rx_id = MasterID;
    can_device->tx_id = CAN_ID_Tx;
    can_device->is_ext = 0U;
    can_device->device_ptr = this;
    can_device->rx_callback = DmCanRxCallback;
    can_device->offline_callback = DmCanOfflineCallback;
    can_device->offline_timeout_ms = MOTOR_LOST_TIMEOUT;

    return CAN_RegisterDevice(can_device);
}

void Motor_DM::PackData(uint8_t* data)
{
    if (data == nullptr)
    {
        return;
    }

    memcpy(data, tx_data, sizeof(tx_data));
}

void Motor_DM::CmdEnable()
{
    BuildCommandFrame(0xFCU);
}

void Motor_DM::CmdDisable()
{
    BuildCommandFrame(0xFDU);
}

void Motor_DM::CmdSaveZero()
{
    BuildCommandFrame(0xFEU);
}

void Motor_DM::CmdClearError()
{
    BuildCommandFrame(0xFBU);
}

void Motor_DM::CmdStoreParams()
{
    const uint8_t can_id_l = static_cast<uint8_t>(CAN_ID & 0xFFU);
    const uint8_t can_id_h = static_cast<uint8_t>((CAN_ID >> 8) & 0x07U);

    memset(tx_data, 0, sizeof(tx_data));
    tx_data[0] = can_id_l;
    tx_data[1] = can_id_h;
    tx_data[2] = 0xAAU;
    tx_data[3] = 0x01U;
    CAN_ID_Tx = 0x7FFU;
    tx_len = 4U;
}

void Motor_DM::CmdReadParam(DM_ParamId rid)
{
    BuildConfigFrame(0x33U, static_cast<uint8_t>(rid), nullptr);
}

void Motor_DM::CmdWriteParam(DM_ParamId rid, float value)
{
    DmDataUnion data_union;
    data_union.f_val = value;
    BuildConfigFrame(0x55U, static_cast<uint8_t>(rid), data_union.bytes);
}

void Motor_DM::CmdWriteParam(DM_ParamId rid, uint32_t value)
{
    DmDataUnion data_union;
    data_union.u32_val = value;
    BuildConfigFrame(0x55U, static_cast<uint8_t>(rid), data_union.bytes);
}

void Motor_DM::ClearTxFrame(uint8_t* data)
{
    if (data == nullptr)
    {
        return;
    }

    memset(data, 0, 8U);
}

int Motor_DM::FloatToUint(float x, float x_min, float x_max, int bits) const
{
    if (x > x_max)
    {
        x = x_max;
    }
    else if (x < x_min)
    {
        x = x_min;
    }

    const float span = x_max - x_min;
    const float offset = x_min;
    return static_cast<int>((x - offset) * static_cast<float>((1 << bits) - 1) / span);
}

float Motor_DM::UintToFloat(int x_int, float x_min, float x_max, int bits) const
{
    const float span = x_max - x_min;
    const float offset = x_min;
    return (static_cast<float>(x_int) * span / static_cast<float>((1 << bits) - 1)) + offset;
}

void Motor_DM::LoadDefaultLimits()
{
    limits.p_max = 12.5f;
    limits.v_max = 30.0f;
    limits.t_max = 10.0f;
    limits.kp_min = 0.0f;
    limits.kp_max = 500.0f;
    limits.kd_min = 0.0f;
    limits.kd_max = 5.0f;
}

void Motor_DM::UpdateTxIdForMode()
{
    switch (mode)
    {
        case DM_Motor_POS:
            CAN_ID_Tx = static_cast<uint16_t>(CAN_ID + DM_POS_MODE);
            tx_len = 8U;
            break;

        case DM_Motor_SPD:
            CAN_ID_Tx = static_cast<uint16_t>(CAN_ID + DM_SPD_MODE);
            tx_len = 4U;
            break;

        case DM_Motor_FPV:
            CAN_ID_Tx = static_cast<uint16_t>(CAN_ID + DM_FPV_MODE);
            tx_len = 8U;
            break;

        case DM_Motor_MIT:
        default:
            CAN_ID_Tx = static_cast<uint16_t>(CAN_ID + DM_MIT_MODE);
            tx_len = 8U;
            break;
    }
}

void Motor_DM::BuildMitFrame()
{
    UpdateTxIdForMode();

    /*
     * MIT 模式协议：
     * D0-D1: p_des[15:0]
     * D2-D3: v_des[11:0]
     * D3-D4: kp[11:0]
     * D5-D6: kd[11:0]
     * D6-D7: t_ff[11:0]
     */
    float direction_k = reverseDirection ? -1.0f : 1.0f;
    float target_angle_use = target.target_angle * direction_k;
    float target_speed_use = target.target_speed * direction_k;
    float torque_use = (target.target_torque + mit_torque_ff) * direction_k;

    const uint16_t pos_tmp = static_cast<uint16_t>(FloatToUint(target_angle_use * kDegToRad, -limits.p_max, limits.p_max, 16));
    const uint16_t vel_tmp = static_cast<uint16_t>(FloatToUint(target_speed_use, -limits.v_max, limits.v_max, 12));
    const uint16_t kp_tmp = static_cast<uint16_t>(FloatToUint(mit_kp, limits.kp_min, limits.kp_max, 12));
    const uint16_t kd_tmp = static_cast<uint16_t>(FloatToUint(mit_kd, limits.kd_min, limits.kd_max, 12));
    const uint16_t tor_tmp = static_cast<uint16_t>(FloatToUint(torque_use, -limits.t_max, limits.t_max, 12));

    tx_data[0] = static_cast<uint8_t>(pos_tmp >> 8);
    tx_data[1] = static_cast<uint8_t>(pos_tmp);
    tx_data[2] = static_cast<uint8_t>(vel_tmp >> 4);
    tx_data[3] = static_cast<uint8_t>(((vel_tmp & 0x0FU) << 4) | (kp_tmp >> 8));
    tx_data[4] = static_cast<uint8_t>(kp_tmp);
    tx_data[5] = static_cast<uint8_t>(kd_tmp >> 4);
    tx_data[6] = static_cast<uint8_t>(((kd_tmp & 0x0FU) << 4) | (tor_tmp >> 8));
    tx_data[7] = static_cast<uint8_t>(tor_tmp);
}

void Motor_DM::BuildPosFrame()
{
    UpdateTxIdForMode();

    /* 位置速度模式：前 4 字节位置 float，后 4 字节速度 float，均为小端。 */
    float target_pos_rad = target.target_angle * kDegToRad;
    float target_vel_rad_s = target.target_speed;

    if (reverseDirection)
    {
        target_pos_rad *= -1;
        target_vel_rad_s *= -1;
    }

    memcpy(&tx_data[0], &target_pos_rad, sizeof(float));
    memcpy(&tx_data[4], &target_vel_rad_s, sizeof(float));
}

void Motor_DM::BuildSpdFrame()
{
    UpdateTxIdForMode();

    /* 速度模式：仅发送 4 字节速度 float。 */
    float target_vel_rad_s = target.target_speed;

    if (reverseDirection)
    {
        target_vel_rad_s *= -1;
    }

    memcpy(&tx_data[0], &target_vel_rad_s, sizeof(float));
    memset(&tx_data[4], 0, 4U);
}

void Motor_DM::BuildFpvFrame()
{
    UpdateTxIdForMode();

    /*
     * 力位混控模式：
     * D0-D3: p_des float
     * D4-D5: v_des * 100 的 uint16，这里是v_des,而是速度最大限制
     * D6-D7: i_des * 10000 的 uint16，这是不是I_des,而是最大电流限制
     */
    float target_pos_rad = target.target_angle * kDegToRad;

    if (reverseDirection)
    {
        target_pos_rad *= -1;
    }

    uint16_t vel_limit = static_cast<uint16_t>(std::abs(target.target_speed) * 100.0f);
    uint16_t current_limit = static_cast<uint16_t>(std::abs(target.target_torque) * 10000.0f);

    if (vel_limit > 10000U)
    {
        vel_limit = 10000U;
    }

    if (current_limit > 10000U)
    {
        current_limit = 10000U;
    }

    memcpy(&tx_data[0], &target_pos_rad, sizeof(float));
    tx_data[4] = static_cast<uint8_t>(vel_limit);
    tx_data[5] = static_cast<uint8_t>(vel_limit >> 8);
    tx_data[6] = static_cast<uint8_t>(current_limit);
    tx_data[7] = static_cast<uint8_t>(current_limit >> 8);
}

void Motor_DM::BuildCommandFrame(uint8_t last_byte)
{
    /*
     * 使能 / 失能 / 保存零点 / 清错命令的数据段格式统一：
     * FF FF FF FF FF FF FF XX
     * 其中 XX 分别为：
     * FC 使能
     * FD 失能
     * FE 保存零点
     * FB 清除错误
     */
    memset(tx_data, 0xFF, sizeof(tx_data));
    tx_data[7] = last_byte;
    CAN_ID_Tx = CAN_ID;
    tx_len = 8U;
}

void Motor_DM::BuildConfigFrame(uint8_t cmd, uint8_t rid, const uint8_t* payload)
{
    /*
     * 参数读写帧统一发到 0x7FF：
     * 读参数：CANID_L CANID_H 0x33 RID
     * 写参数：CANID_L CANID_H 0x55 RID DATA[4]
     */
    const uint8_t can_id_l = static_cast<uint8_t>(CAN_ID & 0xFFU);
    const uint8_t can_id_h = static_cast<uint8_t>((CAN_ID >> 8) & 0x07U);

    memset(tx_data, 0, sizeof(tx_data));
    tx_data[0] = can_id_l;
    tx_data[1] = can_id_h;
    tx_data[2] = cmd;
    tx_data[3] = rid;

    if (payload != nullptr)
    {
        memcpy(&tx_data[4], payload, 4U);
    }

    CAN_ID_Tx = 0x7FFU;
    tx_len = 8U;
}

void Motor_DM::SyncLegacyFields()
{
    targetAngle = target.target_angle;
    targetSpeed = target.target_speed;
    targetTorque = target.target_torque;
    realAngle = feedback.angle_deg;
    realSpeed = feedback.speed_rad_s;
    realTorque = feedback.torque_nm;
}

void Motor_DM::SyncTargetFromLegacyFields()
{
    target.target_angle = targetAngle;
    target.target_speed = targetSpeed;
    target.target_torque = targetTorque;
}

void Motor_DM::CheckProtection()
{
    if (rx_timeout_cnt <= (MOTOR_LOST_TIMEOUT + 10U))
    {
        rx_timeout_cnt++;
    }

    if (rx_timeout_cnt > MOTOR_LOST_TIMEOUT)
    {
        is_safety_stop = 1U;
        everRx = 0;
        target.target_speed = 0.0f;
        target.target_torque = 0.0f;
        target.target_angle = feedback.angle_deg;
        SetZeroOutput();
        return;
    }

    if ((status.mos_temp > kDmMaxTemperature) || (status.coil_temp > kDmMaxTemperature))
    {
        is_safety_stop = 1U;
        SetZeroOutput();
    }
}

#ifndef CHASSIS_CAN_CONFIG_H
#define CHASSIS_CAN_CONFIG_H

/**
 * @file ChassisCAN_Config.h
 * @brief 底盘板的 CAN 配置，由 ChassisBoard 目标通过 CAN_BOARD_CONFIG_HEADER 指定。
 * @details 仅放置配置宏；不要包含业务头文件。编译选项可覆盖本板默认值。
 */
#ifndef CAN_BUS1_PROFILE
#define CAN_BUS1_PROFILE CAN_PROFILE_CLASSIC
#endif
#ifndef CAN_BUS2_PROFILE
#define CAN_BUS2_PROFILE CAN_PROFILE_CLASSIC
#endif
#ifndef CAN_BUS3_PROFILE
#define CAN_BUS3_PROFILE CAN_PROFILE_CLASSIC
#endif

// 需要修改载荷容量、位时序或 TDC 时，在本文件中覆盖对应的 CAN_BUSn_* 宏。

#endif  // CHASSIS_CAN_CONFIG_H

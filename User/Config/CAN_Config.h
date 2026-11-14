#ifndef CAN_CONFIG_H
#define CAN_CONFIG_H

/** @file CAN_Config.h
 * @brief 三路 CAN 的公共配置入口；优先使用板级配置，缺省项保持兼容默认值。
 * @details 位时序宏依次为 Prescaler、Seg1、Seg2、SJW。仅在初始化时应用，
 * 不支持运行中切换。FD 总线按用途隔离，不能混接不支持 FD 的设备。
 */
#define CAN_PROFILE_CLASSIC 0U
#define CAN_PROFILE_FD_DM 1U
#define CAN_PROFILE_FD_BOARDLINK 2U

// 构建目标显式指定配置文件；未指定时沿用以下默认值。
// 指定的文件不存在时直接编译失败，避免静默使用其他板的配置。
#ifdef CAN_BOARD_CONFIG_HEADER
#include CAN_BOARD_CONFIG_HEADER
#endif

#ifndef CAN_BUS1_PROFILE
#define CAN_BUS1_PROFILE CAN_PROFILE_CLASSIC
#endif
#ifndef CAN_BUS2_PROFILE
#define CAN_BUS2_PROFILE CAN_PROFILE_CLASSIC
#endif
#ifndef CAN_BUS3_PROFILE
#define CAN_BUS3_PROFILE CAN_PROFILE_CLASSIC
#endif

// 只对 FD_BOARDLINK 生效；必须为 8/12/16/20/24/32/48/64 字节。
#ifndef CAN_BUS1_MAX_PAYLOAD
#define CAN_BUS1_MAX_PAYLOAD 64U
#endif
#ifndef CAN_BUS2_MAX_PAYLOAD
#define CAN_BUS2_MAX_PAYLOAD 64U
#endif
#ifndef CAN_BUS3_MAX_PAYLOAD
#define CAN_BUS3_MAX_PAYLOAD 64U
#endif

// 当前 Cube 内核时钟为 80 MHz，CCU 必须不分频；变更时需同时修改位时序。
#ifndef CAN_KERNEL_CLOCK_HZ
#define CAN_KERNEL_CLOCK_HZ 80000000U
#endif
#ifndef CAN_BUS1_NOMINAL_TIMING
#define CAN_BUS1_NOMINAL_TIMING {1U, 59U, 20U, 20U}
#endif
#ifndef CAN_BUS2_NOMINAL_TIMING
#define CAN_BUS2_NOMINAL_TIMING {1U, 59U, 20U, 20U}
#endif
#ifndef CAN_BUS3_NOMINAL_TIMING
#define CAN_BUS3_NOMINAL_TIMING {1U, 59U, 20U, 20U}
#endif
#ifndef CAN_BUS1_DATA_TIMING
#define CAN_BUS1_DATA_TIMING {1U, 13U, 2U, 2U}
#endif
#ifndef CAN_BUS2_DATA_TIMING
#define CAN_BUS2_DATA_TIMING {1U, 13U, 2U, 2U}
#endif
#ifndef CAN_BUS3_DATA_TIMING
#define CAN_BUS3_DATA_TIMING {1U, 13U, 2U, 2U}
#endif
// TDC 宏依次为 Offset、Filter，单位为内核时钟周期；FD 启用，经典关闭。
#ifndef CAN_BUS1_TDC
#define CAN_BUS1_TDC {13U, 0U}
#endif
#ifndef CAN_BUS2_TDC
#define CAN_BUS2_TDC {13U, 0U}
#endif
#ifndef CAN_BUS3_TDC
#define CAN_BUS3_TDC {13U, 0U}
#endif

#define CAN_HAS_FD_BOARDLINK ((CAN_BUS1_PROFILE == CAN_PROFILE_FD_BOARDLINK) || (CAN_BUS2_PROFILE == CAN_PROFILE_FD_BOARDLINK) || (CAN_BUS3_PROFILE == CAN_PROFILE_FD_BOARDLINK))
#define CAN_LONG_RX_QUEUE_LENGTH 8U
#define CAN_SHORT_RX_SERVICE_BUDGET 32U
#define CAN_LONG_RX_SERVICE_BUDGET 4U

// BoardLinkTask 的两端必须使用相同帧容量；泛型 BoardLink 也可单独指定模板参数。
#ifndef BOARDLINK_FRAME_BYTES
#define BOARDLINK_FRAME_BYTES 8U
#endif

#endif  // CAN_CONFIG_H

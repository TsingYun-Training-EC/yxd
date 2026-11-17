#ifndef JUDGE_CONFIG_H
#define JUDGE_CONFIG_H

#include <cstdint>

/*
 * 链路使能/端口配置
 * 默认: 图传链路->云台板, 常规链路->底盘板
 */

// #ifdef GIMBAL_BOARD
// #define JUDGE_TRANSMISSION            // 启用裁判系统图传链路
// #define JUDGE_TRANSMISSION_UART_ID 1  // 裁判系统图传链路UART端口
// #endif
//
// #ifdef CHASSIS_BOARD
// #define JUDGE_NORMAL            // 启用裁判系统常规链路
// #define JUDGE_NORMAL_UART_ID 1  // 裁判系统常规链路UART端口
// #endif

/*
 * 帧/缓冲区配置
 */

constexpr size_t JUDGE_TX_BUF_SIZE = 1024;
constexpr size_t JUDGE_RX_BUF_SIZE = 1024;
constexpr size_t JUDGE_TX_MAX_LEN = 256;
constexpr size_t JUDGE_RX_MAX_LEN = 256;

constexpr size_t JUDGE_FRAME_MAX_LEN = 512;

constexpr size_t JUDGE_TX_CALLBACK_MAX_N = 32;
constexpr size_t JUDGE_RX_CALLBACK_MAX_N = 32;

/*
 * 发送频率过高警告
 * 裁判系统对我们向其发送某些帧的频率有限制
 * 开启本功能后，检测到频率过高时将在日志中给出警告
 */

#define JUDGE_WARN_TX_OVERFREQUENCY  // 发送频率过高时日志警告
constexpr float JUDGE_TX_OVERFREQUENCY_THRESHOLD = 1.2f;

#endif  // JUDGE_CONFIG_H

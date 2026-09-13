#ifndef DWT_TIME_H
#define DWT_TIME_H

#include <stdint.h>

#ifndef __cplusplus
extern "C"
{
#endif

/**
 * @brief 初始化DWT
 */
void DWT_Init();

/**
 * @brief DWT溢出检测处理
 */
void DWT_OverflowDetect();

/**
 * @brief 获取DWT总周期数
 * @return 启动到现在的DWT周期数
 */
uint64_t DWT_GetTotalCycles();

/**
 * @brief 获取精确时间 (μs)
 * @return 精确时间 (μs)
 */
uint64_t PreciseTime_Us();

/**
 * @brief 获取精确时间 (ms)
 * @return 精确时间 (ms)
 */
float PreciseTime();

#ifndef __cplusplus
}
#endif

#endif  // DWT_TIME_H

#ifndef CAN_PARA_H
#define CAN_PARA_H

/**
 * @brief 上层使用的逻辑 CAN 通道编号。
 */
typedef enum
{
    CAN_TYPE_1 = 0, /**< 逻辑总线 1，对应 hfdcan1。 */
    CAN_TYPE_2 = 1, /**< 逻辑总线 2，对应 hfdcan2。 */
    CAN_TYPE_3 = 2  /**< 逻辑总线 3，对应 hfdcan3。 */
} CanType_e;

#endif  // CAN_PARA_H

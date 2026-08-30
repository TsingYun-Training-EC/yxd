#ifndef USER_TASKS_H
#define USER_TASKS_H

#include "IMU_Data.h"
#include "VisionData.h"
#include "Messaging.h"

/*
 * 全局话题声明 (供其他文件使用)
 */
extern Topic<IMU_Data_t> imu_topic;
extern Topic<VisionRecvData> aim_data_topic;

#endif  // USER_TASKS_H

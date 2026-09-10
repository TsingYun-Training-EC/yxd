#include "IMU_Data.h"

AttitudeData IMU_Data_t::ToAttitude(const IMU_Data_t& imu_data)
{
    return {
        .angle = {.pitch = imu_data.pitch, .yaw = imu_data.yaw, .roll = imu_data.roll},
        .speed = {.x = imu_data.gyr_X, .y = imu_data.gyr_Y, .z = imu_data.gyr_Z}
    };
}

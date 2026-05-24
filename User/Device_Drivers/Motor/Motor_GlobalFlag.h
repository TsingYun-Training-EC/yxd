#ifndef MOTOR_GLOBAL_FLAG_H
#define MOTOR_GLOBAL_FLAG_H

#include <atomic>

inline std::atomic_bool g_motor_enable_flag{false};

inline bool Global_MotorEnabled()
{
    return g_motor_enable_flag.load(std::memory_order_acq_rel);
}

#endif  // MOTOR_GLOBAL_FLAG_H
